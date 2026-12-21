/* Native-only, in-memory flash and CAN link for the real protocol handlers. */
#include "update.h"
#include <assert.h>
#include <string.h>

static uint8_t memory[0x100000];
static int32_t fail_at;
static int erase_count;
static bool drop_ack, app_running;
static uint32_t interrupt_erase;

int erases(void) { return erase_count; }
void fail_erase(uint32_t base) { interrupt_erase = base; }

void fixture(const uint8_t *factory, uint32_t n)
{
    assert(n <= sizeof memory);
    memset(memory, 0xff, sizeof memory);
    memcpy(memory, factory, n);
    fail_at = -1;
    app_running = false;
    erase_count = 0;
    interrupt_erase = 0;
    drop_ack = false;
}

const uint8_t *flash_at(uint32_t address)
{
    assert(address >= 0x08000000 && address < 0x08100000);
    return memory + (address - 0x08000000);
}

void fail_install_at(int32_t index) { fail_at = index; }
void lose_ack(void) { drop_ack = true; }

bool erase_slot(uint32_t base)
{
    ++erase_count;
    assert(base == ACTIVE || base == STAGING);
    if (interrupt_erase == base) {
        interrupt_erase = 0;
        memset((void *)flash_at(base), 0xff, 4096);
        return false;
    }
    memset((void *)flash_at(base), 0xff, base == ACTIVE ? 0x30000 : STAGE_END - STAGING);
    return true;
}

bool write_word(uint32_t addr, uint32_t value)
{
    assert(!(addr & 3) && ((addr >= ACTIVE && addr < APP_BASE + MAX_SIZE) ||
                           (addr >= STAGING && addr < STAGE_END)));
    if (addr < STAGING && fail_at >= 0 && fail_at-- == 0) return false;
    uint32_t old;
    memcpy(&old, flash_at(addr), 4);
    if (old != UINT32_MAX && old != value) return false;
    memcpy((void *)flash_at(addr), &value, 4);
    return true;
}

uint32_t exchange(uint8_t op, uint32_t arg, uint32_t value)
{
    if (app_running) {
        if (op == HELLO && arg == AUTO_ENTER && value == APP_BASE) {
            app_running = false;
            return TIMEOUT;  /* Reset eats the initial request. */
        }
        if (op == HELLO && arg == AUTO_CHECK) {
            uint32_t crc;
            memcpy(&crc, flash_at(ACTIVE + 8), sizeof crc);
            return crc == value ? OK : BAD_IMAGE;
        }
        return TIMEOUT;
    }
    uint32_t status = receive_command(op, arg, value);
    if (op == HELLO && arg == AUTO_RUN && status == OK) app_running = true;
    if (drop_ack && op == DATA && arg == 40) {
        drop_ack = false;
        return TIMEOUT;
    }
    return status;
}
