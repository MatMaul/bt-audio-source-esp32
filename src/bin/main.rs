#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use bt_audio_source_esp32::app::{App, BtStack, stack_config};
use bt_audio_source_esp32::bond::BondStore;
use bt_classic_embassy::{Buffers, Runner};
use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
use esp_println as _;

extern crate alloc;

/// HCI buffers sized from `BtStack` rather than `DefaultStack`, so shrinking
/// `ACL_MTU` also shrinks the outbound ACL fragment and inbound packet buffers.
type BtBuffers = Buffers<
    { BtStack::MAX_CONTROLLER_PACKET },
    { BtStack::MAX_COMMAND_LEN },
    { BtStack::MAX_ACL_FRAGMENT },
    { BtStack::MAX_SCO_PACKET },
>;

// ESP-IDF's `esp_bredr_tx_power_set` is a thin wrapper around this controller
// entry point, which is part of the linked `btdm_app` controller. The controller
// defaults to a +3 dBm BR/EDR TX power ceiling; allowing +9 dBm gives the PCB
// antenna roughly twice the usable range. Values are the `esp_power_level_t`
// indices: 4 = 0 dBm, 7 = +9 dBm.
unsafe extern "C" {
    fn bredr_txpwr_set(min_power_level: i32, max_power_level: i32) -> i32;
}

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    // generator version: 2.0.0
    // generator parameters: -o esp32 -o esp32-wroom-32d -o unstable-hal -o alloc -o embassy -o ble-trouble -o agents -o esp-backtrace -o defmt

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // The following pins are used to bootstrap the chip. They are available
    // for use, but check the datasheet of the module for more information on them.
    // - GPIO0
    // - GPIO2
    // - GPIO5
    // - GPIO12
    // - GPIO15
    // These GPIO pins are in use by some feature of the module and should not be used.
    let _gpio6 = peripherals.GPIO6;
    let _gpio7 = peripherals.GPIO7;
    let _gpio8 = peripherals.GPIO8;
    let _gpio9 = peripherals.GPIO9;
    let _gpio10 = peripherals.GPIO10;
    let _gpio11 = peripherals.GPIO11;
    let _gpio16 = peripherals.GPIO16;
    let _gpio20 = peripherals.GPIO20;

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 98768);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);

    info!("Embassy initialized!");

    // Open the bond partition and restore the key before the radio starts, so
    // the flash read runs while the controller is not using the other core and
    // the key is available to the first link. A board flashed without
    // `partitions.csv` keeps working, just without persistence.
    let bond_store = match BondStore::from_peripheral(peripherals.FLASH) {
        Ok(store) => Some(store),
        Err(error) => {
            warn!("bond: persistent storage unavailable: {}", error);
            None
        }
    };
    let app = App::new(bond_store);

    // The ESP32 controller is a dual-mode (BR/EDR + BLE) controller. `classic`
    // switches it out of BLE-only mode so the BR/EDR link manager runs and the
    // Classic HCI events and data flow over the same VHCI transport.
    let connector = esp_radio::ble::controller::BleConnector::new(
        peripherals.BT,
        esp_radio::ble::Config::default()
            .with_classic(true)
            .with_bt_max_acl_conn(1),
    )
    .unwrap();

    // The controller is enabled by `BleConnector::new`, which is the state this
    // call requires. Raise the ceiling (and keep 0 dBm as the floor) before any
    // RF activity so inquiry, page, and the ACL link all use it.
    unsafe {
        let result = bredr_txpwr_set(4, 7);
        if result != 0 {
            warn!("BR/EDR TX power setting failed: {}", result);
        }
    }

    // `Runner` initializes the stack on its first pass, then drives the
    // discovery/pairing application over HCI. Constructing the stack inline
    // keeps it out of the async main future twice.
    let mut runner = Runner::with_buffers(
        BtStack::new(stack_config()),
        connector,
        app,
        BtBuffers::new(),
    );
    if let Some(error) = runner.stack().sdp_config_error() {
        warn!("SDP database is invalid: {}", error);
    }
    if let Err(error) = runner.run().await {
        warn!("Bluetooth runner stopped: {}", defmt::Debug2Format(&error));
    }

    info!("Bluetooth runner finished");
    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}
