//! Bare-metal size-measurement harness for Cortex-M0+ (`thumbv6m-none-eabi`).
//!
//! Instantiates the full driver, including the `async` `Ht1621b::new`, using
//! no-op pins/delays so it links standalone. Profile with:
//!
//! ```sh
//! cargo size --example size_m0 --release --target thumbv6m-none-eabi -- -A
//! ```

#![no_std]
#![no_main]

use core::convert::Infallible;
use core::future::Future;
use core::hint::black_box;
use core::pin::pin;
use core::task::{Context, Poll, RawWaker, RawWakerVTable, Waker};

use cortex_m_rt::entry;
use panic_halt as _;

use ht1621b::{Config, Ht1621b};

struct NopPin;

impl embedded_hal::digital::ErrorType for NopPin {
    type Error = Infallible;
}

impl embedded_hal::digital::OutputPin for NopPin {
    fn set_low(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
    fn set_high(&mut self) -> Result<(), Infallible> {
        Ok(())
    }
}

struct NopDelay;

impl embedded_hal::delay::DelayNs for NopDelay {
    fn delay_ns(&mut self, _ns: u32) {}
}

impl embedded_hal_async::delay::DelayNs for NopDelay {
    async fn delay_ns(&mut self, _ns: u32) {}
}

static VTABLE: RawWakerVTable = RawWakerVTable::new(
    |_| RawWaker::new(core::ptr::null(), &VTABLE),
    |_| {},
    |_| {},
    |_| {},
);

fn block_on<F: Future>(fut: F) -> F::Output {
    let mut fut = pin!(fut);
    let waker = unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) };
    let mut cx = Context::from_waker(&waker);
    loop {
        if let Poll::Ready(out) = fut.as_mut().poll(&mut cx) {
            return out;
        }
    }
}

#[entry]
fn main() -> ! {
    let mut async_delay = NopDelay;
    let config = black_box(Config::default());

    let mut lcd = block_on(Ht1621b::new(
        NopPin,
        NopPin,
        NopPin,
        NopDelay,
        &mut async_delay,
        config,
    ));

    lcd.clear();
    lcd.write_byte(arbitrary_int::u6::new(0), black_box(0xEF));
    lcd.set_config(config);

    loop {
        core::hint::spin_loop();
    }
}
