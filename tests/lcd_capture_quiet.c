#include "../src/hw.h"
#include <assert.h>
#include <stdio.h>
static volatile uint32_t regs[256];
static volatile uint16_t lcd_bus;
static unsigned bus_accesses;
static volatile uint32_t *reg(uintptr_t addr) {
    ++bus_accesses;
    return &regs[(addr >> 2) & 255u];
}
#undef REG32
#undef REG16
#define REG32(addr) (*reg(addr))
#define REG16(addr) (*(++bus_accesses, &lcd_bus))
#include "../src/display.c"

static void paint(void *p) {
    uint16_t x = *(uint16_t *)p;
    lcd_rect(x, 20, 3, 4, x);
}

#if HW_TARGET_HW40
int main(void) {
    uint16_t a = 1, b = 12;
    DMA_ISR = DMA_CH1_TC_FLAG;
    bus_accesses = 0;
    lcd_defer_panel(1);
    lcd_render(paint, &a);
    lcd_render(paint, &b);
    assert(!bus_accesses && dirty_count == 2 && frame_buffer[20 * LCD_WIDTH+b] == b);
    lcd_flush_pending();
    assert(bus_accesses && !dirty_count && !lcd_dma_active);
    bus_accesses = 0;
    lcd_render(paint, &a);
    assert(!bus_accesses);
    lcd_defer_panel(0);
    lcd_render(paint, &b);
    assert(bus_accesses && !dirty_count);
    puts("LCD: deferred renders keep both regions off the bus until synchronous flush");
}
#else
static uint8_t window;
uint8_t scope_hw_roll_active(void) { return 1; }
uint8_t scope_hw_roll_lcd_window(void) { return window; }
int main(void) {
    uint16_t a = 1, b = 12;
    lcd_render(paint, &a);
    lcd_render(paint, &b);
    assert(!bus_accesses && pending_count == 4);
    assert(pending_rows[20].left == 1 && pending_rows[20].end == 15);
    window = 1;
    DMA_ISR = DMA_CH1_TE_FLAG;
    lcd_service_pending_rows();
    assert(pending_count == 4);
    DMA_ISR = DMA_CH1_TC_FLAG;
    lcd_service_pending_rows();
    assert(!pending_count && !lcd_dma_active);
    queue_panel_rect(&(dirty_rect_t){0, 0, LCD_WIDTH-1, LCD_HEIGHT-1});
    lcd_service_pending_rows();
    assert(pending_count == LCD_HEIGHT-32);
    while (pending_count) lcd_service_pending_rows();
    assert(frame_buffer[20*LCD_WIDTH+a] == a && frame_buffer[20*LCD_WIDTH+b] == b);
    window = 0;
    lcd_render(paint, &a);
    assert(pending_count == 4);
    bus_accesses = 0;
    lcd_defer_panel(1);
    assert(!pending_count && dirty_count);
    lcd_render(paint, &b);
    lcd_service_pending_rows();
    assert(!bus_accesses);
    lcd_flush_pending();
    assert(bus_accesses && !dirty_count && !lcd_dma_active);
    bus_accesses = 0;
    lcd_render(paint, &a);
    assert(!bus_accesses && dirty_count);
    lcd_defer_panel(0);
    window = 1;
    lcd_render(paint, &b);
    assert(bus_accesses && !pending_count && !dirty_count);
    puts("LCD: roll windows, DMA retry and handoff between roll and block captures OK");
}
#endif
