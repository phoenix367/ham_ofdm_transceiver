/* Flash-resident image on the STM32H743. Code and rodata in bank-1 flash
 * from reset; .data copied to DTCM and .bss zeroed by Reset_Handler.
 * Vector table at 0x08000000, where hardware fetches SP and reset PC. */

MEMORY
{
    /* bank-1 sectors 0 and 1 (128 KB each). The radio image outgrew
     * sector 0 on 2026-12-03 (the status frame's channel byte: 112 B
     * over). ab_flash erases whatever sectors the ELF covers, so the
     * flashing procedure is unchanged; backup-flash still saves sector 0
     * alone -- the board's ORIGINAL firmware, which fitted in it. */
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 256K
    DTCM  (rw) : ORIGIN = 0x20000000, LENGTH = 128K
    AXI   (rw) : ORIGIN = 0x24000000, LENGTH = 512K
    D2    (rw) : ORIGIN = 0x30000000, LENGTH = 288K
    /* D3 domain, CPU access through two bus bridges: the slowest RAM
     * on the part and the right home for cold, frame-cadence data.
     * No RCC gate for CPU access (only autonomous/low-power bits). */
    SRAM4 (rw) : ORIGIN = 0x38000000, LENGTH = 64K
}

_estack = ORIGIN(DTCM) + LENGTH(DTCM);
ENTRY(Reset_Handler)

SECTIONS
{
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH

    _sidata = LOADADDR(.data);
    .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > DTCM AT > FLASH

    /* D2 and DTCM MUST be placed before .bss: the linker assigns input
     * sections to the first output section that matches, and .bss's
     * `*(.bss*)` matches `.bss.g_raw` too. With .bss first, the two
     * lines below matched nothing, g_raw sat in AXI, and adding the
     * receiver to an image overflowed AXI by 100 kB while D2 stayed
     * completely empty. (stm32h743_usb.ld always had this order, which
     * is why the RAM benches were unaffected.)
     *
     * The receiver's two big rings go here by name -- -fdata-sections
     * gives every object its own .bss.<symbol>, so no source change is
     * needed: the raw sample ring (160 kB) and the per-block summary
     * ring (94 kB). Both are written before they are read on any path
     * that matters, but they are zeroed anyway -- see below. */
    .d2_bss (NOLOAD) : {
        . = ALIGN(8); _sd2bss = .;
        *(.bss.g_raw) *(.bss.g_blk) *(.bss.g_stream_blocks) *(.d2_bss*)
        . = ALIGN(8); _ed2bss = .;
    } > D2

    .dtcm_bss (NOLOAD) : {
        . = ALIGN(8); _sdtcmbss = .;
        /* the receiver's data-LLR store: 3 x MAX_LLRS x 4 B. At the
         * radio build's MAX_LLRS=4416 that is 53 kB, which AXI cannot
         * take on top of everything else but DTCM can -- and the LLR
         * store is the hottest large object in the demod, so DTCM is
         * where it wants to be anyway. */
        *(.bss.g_d64)
        /* the carrier-sense ring: touched every 12 kHz tick from the
         * ISR, and the 960 B that put AXI 504 B over when its call
         * site became real. DTCM is where an ISR-hot ring belongs. */
        *(.bss.g_cs)
        /* broadcast engine: src payload + one group's packet bits */
        *(.bss.g_bc_src) *(.bss.g_bc_blocks)
        /* the interference-weighting accumulators (rx_stream.c): ~10 kB
         * at MAX_SYMS 280 that AXI, 1.7 kB over, could not take */
        *(.bss.g_wacc)
        *(.dtcm_bss*)
        . = ALIGN(8); _edtcmbss = .;
    } > DTCM

    /* The station lives in SRAM4: it runs at frame cadence from the
     * main loop only (never the ISR), so D3 latency is irrelevant, and
     * its 58 kB (ST_MSG_MAX 3328) would not fit DTCM beside the LLR
     * store and the stack. The 16-block stream TX buffer joins the
     * rings in D2 for the same reason. */
    .sram4_bss (NOLOAD) : {
        . = ALIGN(8); _ssram4bss = .;
        *(.bss.g_st)
        . = ALIGN(8); _esram4bss = .;
    } > SRAM4

    /* .results first, so the beacon keeps its fixed address at the base
     * of AXI (0x24000000) whatever else lands in .bss. */
    .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.results) *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > AXI

    /DISCARD/ : { *(.ARM.exidx*) }
}
