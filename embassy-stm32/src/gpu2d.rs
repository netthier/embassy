use core::marker::PhantomData;
use core::task::Poll;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::waitqueue::AtomicWaker;

use crate::interrupt::typelevel::Interrupt as _;
use crate::pac::gpu2d::Gpu2d as Regs;
use crate::pac::gpu2d::regs::SysInterruptEnable;
use crate::rcc::SealedRccPeripheral;
use crate::{Peri, interrupt, peripherals, rcc};

// TODO: Handle cache hold stuff

/// GPU2D error
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    System(u32),
}

/// Command list completion interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let regs = T::regs();
        if !regs.itctrl().read().clc() {
            return;
        }

        regs.itctrl().modify(|w| w.set_clc(false));
        cortex_m::asm::dsb();

        T::state().waker.wake();
    }
}

/// Error interrupt handler.
pub struct ErrorInterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::ErrorInterrupt> for ErrorInterruptHandler<T> {
    unsafe fn on_interrupt() {
        // https://web.archive.org/web/20261229104815/https://community.st.com/stm32-mcus-touchgfx-and-gui-33/gpu2d-trouble-on-stm32h7s78-dk-157168
        let regs = T::regs();
        let status = regs.sys_interrupt().read();
        regs.sys_interrupt().write_value(status);
        cortex_m::asm::dsb();

        let state = T::state();
        state.error.fetch_or(status.0, Ordering::Release);
        state.waker.wake();
    }
}

/// GPU2D driver.
pub struct Gpu2d<'d, T: Instance> {
    info: &'static Info,
    state: &'static State,
    _phantom: PhantomData<&'d mut T>,
}

impl<'d, T: Instance> Gpu2d<'d, T> {
    /// Create a new GPU2D driver
    pub fn new(
        _peri: Peri<'d, T>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>>
        + interrupt::typelevel::Binding<T::ErrorInterrupt, ErrorInterruptHandler<T>>
        + 'd,
    ) -> Self {
        rcc::enable_and_reset::<T>();

        let state = T::state();
        state.error.store(0, Ordering::Relaxed);

        T::Interrupt::unpend();
        T::ErrorInterrupt::unpend();
        unsafe { T::Interrupt::enable() };
        unsafe { T::ErrorInterrupt::enable() };

        Self {
            info: T::info(),
            state,
            _phantom: PhantomData,
        }
    }

    /// Enable the error interrupt sources
    pub fn enable_error_interrupts(&mut self) {
        // https://web.archive.org/web/20261229104815/https://community.st.com/stm32-mcus-touchgfx-and-gui-33/gpu2d-trouble-on-stm32h7s78-dk-157168
        self.info
            .regs
            .sys_interrupt_enable()
            .write_value(SysInterruptEnable(0x7E));
    }

    /// Get the ID of the last completed command list
    pub fn last_completed_command_list_id(&self) -> u32 {
        T::regs().clid().read().id()
    }

    /// Wait until the command list with the given ID has completed
    pub async fn wait_command_list_complete(&self, cl_id: u32) -> Result<(), Error> {
        core::future::poll_fn(|cx| {
            self.state.waker.register(cx.waker());
            poll_wait_command_list_complete(&T::regs(), T::state(), cl_id)
        })
        .await
    }
}

fn poll_wait_command_list_complete(regs: &Regs, state: &State, cl_id: u32) -> Poll<Result<(), Error>> {
    let error = state.error.load(Ordering::Acquire);
    if error != 0 {
        Poll::Ready(Err(Error::System(error)))
    } else if regs.clid().read().id() >= cl_id {
        Poll::Ready(Ok(()))
    } else {
        Poll::Pending
    }
}

/// Blocking wait until the command list with the given ID has completed
pub fn blocking_wait_command_list_complete<T: Instance>(cl_id: u32) -> Result<(), Error> {
    loop {
        if let Poll::Ready(res) = poll_wait_command_list_complete(&T::regs(), T::state(), cl_id) {
            return res;
        }
        cortex_m::asm::wfe();
    }
}

impl<'d, T: Instance> Drop for Gpu2d<'d, T> {
    fn drop(&mut self) {
        self.info.rcc.disable();
    }
}

struct State {
    waker: AtomicWaker,
    error: AtomicU32,
}

impl State {
    const fn new() -> Self {
        Self {
            waker: AtomicWaker::new(),
            error: AtomicU32::new(0),
        }
    }
}

peri_trait!(
    irqs: [Interrupt, ErrorInterrupt],
);

foreach_peripheral!(
    (gpu2d, $inst:ident) => {
        #[allow(private_interfaces)]
        impl SealedInstance for peripherals::$inst {
            fn info() -> &'static Info {
                static INFO: Info = Info {
                    regs: crate::pac::$inst,
                    rcc: crate::peripherals::$inst::RCC_INFO,
                };
                &INFO
            }
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }

        impl Instance for peripherals::$inst {
            type Interrupt = crate::_generated::peripheral_interrupts::$inst::GLOBAL;
            type ErrorInterrupt = crate::_generated::peripheral_interrupts::$inst::ER;
        }
    };
);
