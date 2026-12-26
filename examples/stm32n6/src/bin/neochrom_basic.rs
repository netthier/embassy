#![no_std]
#![no_main]

extern crate alloc;

#[global_allocator]
static HEAP: LlffHeap = LlffHeap::empty();

#[path = "../rk050hr18c.rs"]
mod rk050hr18c;

use core::alloc::{GlobalAlloc, Layout};

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::{
    bind_interrupts,
    ltdc::{self, Ltdc, LtdcLayer, LtdcLayerConfig, PixelFormat},
    pac::{self},
    peripherals,
    rif::{RifMaster, RifMasterAttributes, RifPeripheral, RifPeripheralAttributes},
};
use embedded_alloc::LlffHeap;
use nemagfx_sys::{
    NEMA_RGB565, color_var_t, nema_bind_dst_tex, nema_buffer_t, nema_cl_bind, nema_cl_create, nema_cl_submit,
    nema_clear, nema_enable_gradient, nema_fill_triangle, nema_get_error, nema_init, nema_interpolate_tri_colors,
    nema_rb_init, nema_ringbuffer_t, nema_set_blend, nema_set_clip,
};
use panic_probe as _;

use crate::rk050hr18c::{HEIGHT, LTDC_CONFIG, Rk050Hr18c, WIDTH};

const FB0_BASE: usize = 0x3420_0000; // AXISRAM3..4
const FB1_BASE: usize = 0x342E_0000; // AXISRAM5..6
const FB_PIXELS: usize = WIDTH as usize * HEIGHT as usize;

bind_interrupts!(struct Irqs {
    LTDC_LO => ltdc::InterruptHandler<peripherals::LTDC>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    // the N6 bootloader boots the app with interrupts disabled
    unsafe { cortex_m::interrupt::enable() }

    unsafe {
        embedded_alloc::init!(HEAP, 8192);
    }

    // DK uses external SMPS (UM3300 Tab.6); embassy default = internal SMPS hangs init() at VOSRDY.
    let mut config = embassy_stm32::Config::default();
    config.rcc.supply_config = embassy_stm32::rcc::SupplyConfig::External;
    let p = embassy_stm32::init(config);

    enable_all_sram();
    promote_ltdc_and_gpu2d_masters_to_secure();
    enable_gpu_clocks();

    let mut panel = Rk050Hr18c::new(p.PE1, p.PQ3, p.PQ6);
    panel.power_on().await;

    // Full 24-bit RGB888 LTDC pin mapping from UM3300 §8.3.
    let mut ltdc = Ltdc::<_, ltdc::Rgb888>::new_with_pins(
        p.LTDC, p.PB13, // CLK
        p.PB14, // HSYNC
        p.PE11, // VSYNC
        p.PG13, // DE
        p.PG15, p.PA7, p.PB2, p.PG6, p.PH3, p.PH6, p.PA8, p.PA2, // B0..B7
        p.PG12, p.PG1, p.PA1, p.PA0, p.PB15, p.PB12, p.PB11, p.PG8, // G0..G7
        p.PG0, p.PD9, p.PD15, p.PB4, p.PH4, p.PA15, p.PG11, p.PD8, // R0..R7
        Irqs,
    );
    ltdc.init(&LTDC_CONFIG);

    let layer_config = LtdcLayerConfig {
        pixel_format: PixelFormat::RGB565,
        layer: LtdcLayer::Layer1,
        window_x0: 0,
        window_x1: WIDTH,
        window_y0: 0,
        window_y1: HEIGHT,
    };

    ltdc.init_layer(&layer_config, None);
    ltdc.init_buffer(LtdcLayer::Layer1, FB0_BASE as _);
    pac::LTDC.srcr().write(|w| w.set_imr(true));

    unsafe { (FB0_BASE as *mut u16).write_bytes(10, FB_PIXELS) };
    info!("initializing neochrom GPU");

    unsafe {
        nema_init();
    }

    let mut cl = unsafe { nema_cl_create() };

    let w = WIDTH as f32;
    let h = HEIGHT as f32;
    unsafe {
        nema_cl_bind(&raw mut cl);
        nema_bind_dst_tex(FB0_BASE, WIDTH as _, HEIGHT as _, NEMA_RGB565, (WIDTH * 2) as _);

        nema_set_clip(0, 0, w as _, h as _);
        nema_clear(0);
        nema_enable_gradient(1);
        let mut r = color_var_t {
            r: 255.,
            g: 0.,
            b: 0.,
            a: 255.,
        };
        let mut g = color_var_t {
            r: 0.,
            g: 255.,
            b: 0.,
            a: 255.,
        };
        let mut b = color_var_t {
            r: 0.,
            g: 0.,
            b: 255.,
            a: 255.,
        };
        nema_interpolate_tri_colors(0., 0., w / 2., h, w, 0., &raw mut r, &raw mut g, &raw mut b);
        nema_fill_triangle(0, 0, w as i32 / 2, h as _, w as _, 0, 0);
        nema_cl_submit(&raw mut cl);
        let err = nema_get_error();
        info!("{}", err);
    }

    loop {}
}

/// Enable run-mode clocks for every AXISRAM / AHBSRAM bank. embassy-stm32's N6 init only
/// sets the low-power gates, which leaves AXISRAM3-6 un-clocked for bus masters.
/// (Taken from `lcd.rs`)
fn enable_all_sram() {
    pac::RCC.memenr().modify(|w| {
        w.set_axisram1en(true);
        w.set_axisram2en(true);
        w.set_axisram3en(true);
        w.set_axisram4en(true);
        w.set_axisram5en(true);
        w.set_axisram6en(true);
        w.set_ahbsram1en(true);
        w.set_ahbsram2en(true);
        w.set_bkpsramen(true);
    });
}

/// Promote the LTDC and DMA2D AXI master attributes so the RISAF default region
/// (secure + CID=1 + privileged — RM0486 §7.4.4) accepts their framebuffer reads /
/// writes. See RM0486 §6.3.2 Table 22 for the master-index / RISUP-index mapping:
///   - DMA2D  → RIMU master 8,  RISUP 101 → SECCFGR3 bit 5
///   - LTDC_L1 → RIMU master 10, RISUP 103 → SECCFGR3 bit 7
///   - LTDC_L2 → RIMU master 11, RISUP 104 → SECCFGR3 bit 8 (in SECCFGR3)
/// (Taken from `lcd.rs`)
fn promote_ltdc_and_gpu2d_masters_to_secure() {
    for rif_master in [RifMaster::Gpu2d, RifMaster::LtdcL1, RifMaster::LtdcL2] {
        rif_master.set_attributes(&RifMasterAttributes::new(1, true, true));
    }

    for rif_periph in [RifPeripheral::Gpu2d, RifPeripheral::LtdcL1, RifPeripheral::LtdcL2] {
        rif_periph.set_attributes(&RifPeripheralAttributes::new(true, true));
    }
}

fn enable_gpu_clocks() {
    pac::RCC.ahb5enr().modify(|w| {
        w.set_gpu2den(true);
    });
    pac::RCC.ahb5lpenr().modify(|w| {
        w.set_gpu2dlpen(true);
    });
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_reg_read(reg: u32) -> u32 {
    unsafe {
        (embassy_stm32::pac::GPU2D.as_ptr() as *mut u32)
            .byte_add(reg as _)
            .read_volatile()
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_reg_write(reg: u32, value: u32) {
    unsafe {
        (embassy_stm32::pac::GPU2D.as_ptr() as *mut u32)
            .byte_add(reg as _)
            .write_volatile(value)
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_mutex_lock(_: ::core::ffi::c_int) -> ::core::ffi::c_int {
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_mutex_unlock(_: ::core::ffi::c_int) -> ::core::ffi::c_int {
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_buffer_create(size: ::core::ffi::c_int) -> nema_buffer_t {
    let base_virt = unsafe { nema_host_malloc(size as _) };

    nema_buffer_t {
        size,
        fd: 0,
        base_virt,
        base_phys: base_virt as usize,
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_buffer_create_pool(_pool: ::core::ffi::c_int, size: ::core::ffi::c_int) -> nema_buffer_t {
    unsafe { nema_buffer_create(size) }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_host_malloc(size: usize) -> *mut ::core::ffi::c_void {
    unsafe { HEAP.alloc(Layout::from_size_align(size, 4).unwrap()) as _ }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_host_free(_ptr: *mut ::core::ffi::c_void) {
    // todo
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_wait_irq_cl(_cl_id: ::core::ffi::c_int) -> ::core::ffi::c_int {
    0
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_buffer_map(bo: *mut nema_buffer_t) -> *mut ::core::ffi::c_void {
    unsafe { (*bo).base_virt }
}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_buffer_flush(bo: *mut nema_buffer_t) {}

#[unsafe(no_mangle)]
pub unsafe extern "C" fn nema_sys_init() -> i32 {
    info!("meow");
    static mut RING_BUFFER: nema_ringbuffer_t = nema_ringbuffer_t {
        bo: nema_buffer_t {
            size: 0,
            fd: 0,
            base_virt: core::ptr::null_mut(),
            base_phys: 0,
        },
        offset: 0,
        last_submission_id: 0,
    };

    unsafe {
        RING_BUFFER.bo = nema_buffer_create(1024);
        nema_rb_init(&raw mut RING_BUFFER, 1)
    }
}
