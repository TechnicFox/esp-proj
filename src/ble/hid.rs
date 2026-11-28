use core::cell::RefCell;
use critical_section::Mutex;
use embassy_futures::select::{select, Either};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use esp_hal::peripherals::BT;
use esp_radio::ble::Config as BleConfig;
use esp_radio::ble::controller::BleConnector;
use static_cell::StaticCell;
use trouble_host::prelude::*;
use bt_hci::uuid::descriptors::CLIENT_CHARACTERISTIC_CONFIGURATION;

use crate::transport::TransportError;
use crate::transport::Transport;
use shared::TelemetryFrame;

use log::info;

// ---------------------------------------------------------------------------
// HID Report Descriptor (3-button mouse, X/Y/Wheel, Report ID 1)
// ---------------------------------------------------------------------------
//
// Byte layout of each input report:
//   [0] Report ID = 0x01
//   [1] Buttons  (bit0=Btn1, bit1=Btn2, bit2=Btn3)
//   [2] X        (signed, -127..127, relative)
//   [3] Y        (signed, -127..127, relative)
//   [4] Wheel    (signed, -127..127, relative)

const HID_REPORT_DESCRIPTOR: &[u8] = &[
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x02, // Usage (Mouse)
    0xA1, 0x01, // Collection (Application)
    0x85, 0x01, //   Report ID (1)
    0x09, 0x01, //   Usage (Pointer)
    0xA1, 0x00, //   Collection (Physical)
    0x05, 0x09, //     Usage Page (Buttons)
    0x19, 0x01, //     Usage Minimum (Button 1)
    0x29, 0x03, //     Usage Maximum (Button 3)
    0x15, 0x00, //     Logical Minimum (0)
    0x25, 0x01, //     Logical Maximum (1)
    0x95, 0x03, //     Report Count (3)
    0x75, 0x01, //     Report Size (1)
    0x81, 0x02, //     Input (Data, Variable, Absolute)
    0x95, 0x01, //     Report Count (1)
    0x75, 0x05, //     Report Size (5)
    0x81, 0x01, //     Input (Constant)
    0x05, 0x01, //     Usage Page (Generic Desktop)
    0x09, 0x30, //     Usage (X)
    0x09, 0x31, //     Usage (Y)
    0x09, 0x38, //     Usage (Wheel)
    0x15, 0x81, //     Logical Minimum (-127)
    0x25, 0x7F, //     Logical Maximum (127)
    0x95, 0x03, //     Report Count (3)
    0x75, 0x08, //     Report Size (8)
    0x81, 0x06, //     Input (Data, Variable, Relative)
    0xC0,       //   End Collection
    0xC0,       // End Collection
];

const HID_INFORMATION: &[u8] = &[0x11, 0x01, 0x00, 0x02]; // bcdHID 1.11, country 0, flags

// ---------------------------------------------------------------------------
// Shared state between sync Transport::send and async BLE task
// ---------------------------------------------------------------------------

static MOUSE_REPORT: Mutex<RefCell<Option<[u8; 5]>>> =
    Mutex::new(RefCell::new(None));

/// Convert a telemetry frame into a 5-byte HID mouse input report.
fn telemetry_to_mouse_report(frame: &TelemetryFrame) -> [u8; 5] {
    let roll = frame.palm.attitude.roll;
    let pitch = frame.palm.attitude.pitch;

    // Map palm roll/pitch to mouse X/Y deltas with a gain of 50 units/radian.
    let x = (roll * 50.0_f32).clamp(-127.0, 127.0) as i8 as u8;
    let y = (-(pitch) * 50.0_f32).clamp(-127.0, 127.0) as i8 as u8;

    // Index-finger readiness acts as left-click (simple threshold placeholder).
    let buttons = if frame.fingers[0].status == shared::SensorStatus::Ready {
        0x01
    } else {
        0x00
    };

    [0x01, buttons, x, y, 0x00]
}

// ---------------------------------------------------------------------------
// Transport implementation
// ---------------------------------------------------------------------------

pub struct BleHidTransport;

impl Transport for BleHidTransport {
    type Error = TransportError;

    fn send(&mut self, frame: &TelemetryFrame) -> Result<(), Self::Error> {
        let report = telemetry_to_mouse_report(frame);
        critical_section::with(|cs| {
            *MOUSE_REPORT.borrow(cs).borrow_mut() = Some(report);
        });
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// BLE HID task
// ---------------------------------------------------------------------------

/// Runs the BLE HID mouse service over `trouble-host` + `esp-radio`.
///
/// This future never returns. It initialises the BLE controller, builds the
/// HID-over-GATT attribute table, advertises, accepts connections, and sends
/// HID input-report notifications whenever a new mouse report is available.
pub async fn run_ble_hid(bt: BT<'static>) -> ! {
    let connector = BleConnector::new(bt, BleConfig::default())
        .expect("BLE connector init failed");
    let controller = ExternalController::<BleConnector<'static>, 4>::new(connector);

    static RESOURCES: StaticCell<
        HostResources<
            ExternalController<BleConnector<'static>, 4>,
            DefaultPacketPool,
            1,
            3,
            1,
            0,
        >,
    > = StaticCell::new();
    let resources = RESOURCES.init(HostResources::new());

    let stack = trouble_host::new(controller, resources)
        .set_random_address(Address::random([0x02, 0x11, 0x22, 0x33, 0x44, 0x55]))
        .build();

    loop {
        let mut runner = stack.runner();
        let mut peripheral = stack.peripheral();

        // ---- Build HID GATT attribute table ----
        let mut table: AttributeTable<NoopRawMutex, 40> = AttributeTable::new();

        let mut hid_svc = table.add_service(Service::new(0x1812u16));

        // HID Information (0x2A4A) – read only
        hid_svc.add_characteristic_ro(0x2A4Au16, HID_INFORMATION).build();

        // Report Map (0x2A4B) – read only
        hid_svc.add_characteristic_ro(0x2A4Bu16, HID_REPORT_DESCRIPTOR).build();

        // Report (0x2A4D) – read/write/notify + CCCD at value_handle+1
        static REPORT_STORAGE: StaticCell<[u8; 5]> = StaticCell::new();
        static CCCD_STORAGE: StaticCell<[u8; 2]> = StaticCell::new();
        let report_storage = REPORT_STORAGE.init([0u8; 5]);
        let cccd_storage = CCCD_STORAGE.init([0u8; 2]);
        let mut report_char_builder = hid_svc.add_characteristic(
            0x2A4Du16,
            &[
                CharacteristicProp::Read,
                CharacteristicProp::Write,
                CharacteristicProp::Notify,
            ],
            &[0u8; 5],
            report_storage,
        );
        let _cccd = report_char_builder.add_descriptor(
            CLIENT_CHARACTERISTIC_CONFIGURATION,
            AttPermissions::default(),
            &[0u8; 2],
            cccd_storage,
        );
        let report_char = report_char_builder.build();

        // Protocol Mode (0x2A4E) – read/write
        static PROTO_STORAGE: StaticCell<[u8; 1]> = StaticCell::new();
        let proto_storage = PROTO_STORAGE.init([0u8; 1]);
        hid_svc
            .add_characteristic(
                0x2A4Eu16,
                &[CharacteristicProp::Read, CharacteristicProp::Write],
                &[0u8; 1],
                proto_storage,
            )
            .build();

        let server = AttributeServer::<NoopRawMutex, DefaultPacketPool, 40, 1>::new(table);

        // ---- Advertising data ----
        let mut adv_data = [0u8; 31];
        let adv_len = AdStructure::encode_slice(
            &[
                AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
                AdStructure::CompleteLocalName(b"BIHMO-Mouse"),
            ],
            &mut adv_data,
        )
        .unwrap();

        let mut scan_data = [0u8; 31];
        let _scan_len = AdStructure::encode_slice(
            &[AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED)],
            &mut scan_data,
        )
        .unwrap();

        // ---- Run stack runner + peripheral loop concurrently ----
        match select(
            runner.run(),
            async {
                loop {
                    info!("BLE: advertising");
                    let acceptor = peripheral
                        .advertise(
                            &Default::default(),
                            Advertisement::ConnectableScannableUndirected {
                                adv_data: &adv_data[..adv_len],
                                scan_data: &scan_data,
                            },
                        )
                        .await
                        .expect("advertise failed");

                    let conn = acceptor
                        .accept()
                        .await
                        .expect("accept failed")
                        .with_attribute_server(&server)
                        .expect("attribute server failed");
                    info!("BLE: connected");

                    // Handle connection until disconnect
                    let mut disconnected = false;
                    while !disconnected {
                        match conn.next().await {
                            GattConnectionEvent::Disconnected { reason } => {
                                info!("BLE: disconnected reason={:?}", reason);
                                disconnected = true;
                            }
                            GattConnectionEvent::Gatt {
                                event: GattEvent::Write(event),
                            } => {
                                let _ = event.accept().unwrap().send().await;
                            }
                            _ => {}
                        }

                        // Send pending mouse report via notification
                        critical_section::with(|cs| {
                            if let Some(report) = MOUSE_REPORT.borrow(cs).borrow_mut().take() {
                                let _ = server.notify(&stack, report_char.handle, &report);
                            }
                        });
                    }
                }
            },
        )
        .await
        {
            Either::First(_) => info!("BLE: stack runner exited"),
            Either::Second(_) => info!("BLE: connection loop exited"),
        }

        // Restart advertising loop.
    }
}
