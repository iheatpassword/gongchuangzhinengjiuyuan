#include "storage.h"
#include "octospi.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <string.h>

#define SLOT_A          0xFFE000u
#define SECTOR_SIZE     4096u
#define PAGE_SIZE       256u
#define RECORD_MAGIC    0x31464347u  /* 低地址起依次为 G C F 1 */
#define NO_ADDRESS      UINT32_MAX
#define IO_TIMEOUT_MS   20u
#define BUSY_TIMEOUT_MS 1000u

enum {
    READ_ID = 0x9F, READ_SR1 = 0x05, READ_SR2 = 0x35, WRITE_ENABLE = 0x06,
    READ_DATA = 0x03, QUAD_READ = 0x6B, PAGE_PROGRAM = 0x02, SECTOR_ERASE = 0x20
};

typedef struct {
    uint32_t magic;
    uint32_t sequence;
    uint16_t version;
    uint16_t size;
    uint8_t data[STORAGE_MAX_PAYLOAD];
    uint32_t crc;
} record_t;

_Static_assert(sizeof(record_t) == PAGE_SIZE && offsetof(record_t, crc) == 252,
               "storage record must fit exactly one flash page");

/* 一次操作独占总线和暂存页，避免小任务栈上分配两页缓冲。 */
static atomic_flag busy = ATOMIC_FLAG_INIT;
static bool initialized;
static bool quad_read;
static record_t pages[2];

static int hal_result(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)
        return ERR_OK;
    if (status == HAL_TIMEOUT || (hospi1.ErrorCode & HAL_OSPI_ERROR_TIMEOUT))
        return ERR_TIMEOUT;
    return status == HAL_BUSY ? ERR_STATE : ERR_IO;
}

/* 所有指令及地址都走单线；仅 6Bh 的数据阶段使用四线。 */
static int command(uint8_t opcode, uint32_t address, uint32_t size)
{
    OSPI_RegularCmdTypeDef cmd = {0};
    cmd.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    cmd.FlashId = HAL_OSPI_FLASH_ID_1;
    cmd.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    cmd.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    cmd.Instruction = opcode;
    if (address != NO_ADDRESS) {
        cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
        cmd.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
        cmd.Address = address;
    }
    if (size) {
        cmd.DataMode = opcode == QUAD_READ ? HAL_OSPI_DATA_4_LINES : HAL_OSPI_DATA_1_LINE;
        cmd.DummyCycles = opcode == QUAD_READ ? 8u : 0u;
        cmd.NbData = size;
    }
    return hal_result(HAL_OSPI_Command(&hospi1, &cmd, IO_TIMEOUT_MS));
}

static int read_bytes(uint8_t opcode, uint32_t address, void *data, uint32_t size)
{
    int rc = command(opcode, address, size);
    if (rc != ERR_OK)
        return rc;
    return hal_result(HAL_OSPI_Receive(&hospi1, data, IO_TIMEOUT_MS));
}

static int wait_ready(void)
{
    uint32_t start = HAL_GetTick();
    uint8_t sr;
    do {
        int rc = read_bytes(READ_SR1, NO_ADDRESS, &sr, 1);
        if (rc != ERR_OK)
            return rc;
        if (!(sr & 1u))
            return ERR_OK;
    } while (HAL_GetTick() - start < BUSY_TIMEOUT_MS);
    return ERR_TIMEOUT;
}

static int write_enable(void)
{
    int rc = command(WRITE_ENABLE, NO_ADDRESS, 0);
    if (rc != ERR_OK)
        return rc;
    uint8_t sr;
    rc = read_bytes(READ_SR1, NO_ADDRESS, &sr, 1);
    if (rc != ERR_OK)
        return rc;
    return (sr & 2u) ? ERR_OK : ERR_IO;
}

int storage_init(void)
{
    if (atomic_flag_test_and_set(&busy))
        return ERR_STATE;
    initialized = false;
    int rc = ERR_STATE;
    uint8_t id[3], sr2;
    if (hospi1.Instance == OCTOSPI1 && hospi1.State == HAL_OSPI_STATE_READY) {
        rc = wait_ready();
        if (rc == ERR_OK)
            rc = read_bytes(READ_ID, NO_ADDRESS, id, sizeof(id));
        if (rc == ERR_OK && (id[0] != 0xEF || (id[1] != 0x40 && id[1] != 0x70) || id[2] != 0x18))
            rc = ERR_IO;
        if (rc == ERR_OK)
            rc = read_bytes(READ_SR2, NO_ADDRESS, &sr2, 1);
        if (rc == ERR_OK) {
            quad_read = (sr2 & 2u) != 0;
            initialized = true;
        }
    }
    atomic_flag_clear(&busy);
    return rc;
}

static uint32_t record_crc(const record_t *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < offsetof(record_t, crc); ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

static int read_page(unsigned slot, record_t *p)
{
    return read_bytes(quad_read ? QUAD_READ : READ_DATA, SLOT_A + slot * SECTOR_SIZE,
                      p, sizeof(*p));
}

/* 每次扫描两个副本。通信失败原样上报，不能把读失败的槽当成可擦除的空槽。 */
static int scan(int *latest)
{
    if (!initialized)
        return ERR_STATE;
    int rc = wait_ready();
    if (rc != ERR_OK)
        return rc;
    *latest = -1;
    for (int i = 0; i < 2; ++i) {
        record_t *p = &pages[i];
        rc = read_page(i, p);
        if (rc != ERR_OK)
            return rc;
        if (p->magic != RECORD_MAGIC || !p->size || p->size > STORAGE_MAX_PAYLOAD ||
            p->crc != record_crc(p))
            continue;
        if (*latest < 0 || (p->sequence - pages[*latest].sequence) < 0x80000000u)
            *latest = i;
    }
    return ERR_OK;
}

int storage_load(uint16_t version, void *data, size_t size)
{
    if (!data || !size || size > STORAGE_MAX_PAYLOAD)
        return ERR_INVAL;
    if (atomic_flag_test_and_set(&busy))
        return ERR_STATE;
    int latest;
    int rc = scan(&latest);
    if (rc == ERR_OK) {
        if (latest < 0 || pages[latest].version != version || pages[latest].size != size)
            rc = STORAGE_NO_RECORD;
        else
            memcpy(data, pages[latest].data, size);
    }
    atomic_flag_clear(&busy);
    return rc;
}

static int replace_page(unsigned slot, record_t *p)
{
    uint32_t address = SLOT_A + slot * SECTOR_SIZE;
    int rc = write_enable();
    if (rc == ERR_OK)
        rc = command(SECTOR_ERASE, address, 0);
    if (rc == ERR_OK)
        rc = wait_ready();
    if (rc == ERR_OK)
        rc = write_enable();
    if (rc == ERR_OK)
        rc = command(PAGE_PROGRAM, address, sizeof(*p));
    if (rc == ERR_OK)
        rc = hal_result(HAL_OSPI_Transmit(&hospi1, (uint8_t *)p, IO_TIMEOUT_MS));
    if (rc == ERR_OK)
        rc = wait_ready();
    if (rc == ERR_OK) {
        record_t *verify = &pages[1u - slot];
        rc = read_page(slot, verify);
        if (rc == ERR_OK && memcmp(p, verify, sizeof(*p)) != 0)
            rc = ERR_IO;
    }
    return rc;
}

int storage_save(uint16_t version, const void *data, size_t size)
{
    if (!data || !size || size > STORAGE_MAX_PAYLOAD)
        return ERR_INVAL;
    if (atomic_flag_test_and_set(&busy))
        return ERR_STATE;
    int latest;
    int rc = scan(&latest);
    if (rc == ERR_OK) {
        const record_t *old = latest < 0 ? NULL : &pages[latest];
        if (!old || old->version != version || old->size != size || memcmp(old->data, data, size)) {
            unsigned slot = latest == 0 ? 1u : 0u;
            record_t *p = &pages[slot];
            memset(p, 0xFF, sizeof(*p));
            p->magic = RECORD_MAGIC;
            p->sequence = old ? old->sequence + 1u : 1u;
            p->version = version;
            p->size = (uint16_t)size;
            memcpy(p->data, data, size);
            p->crc = record_crc(p);
            rc = replace_page(slot, p);
        }
    }
    atomic_flag_clear(&busy);
    return rc;
}

static int check_blank(void)
{
    uint8_t block[64];
    for (uint32_t offset = 0; offset < 2 * SECTOR_SIZE; offset += sizeof(block)) {
        if (read_bytes(READ_DATA, SLOT_A + offset, block, sizeof(block)) != ERR_OK)
            return ERR_IO;
        for (size_t i = 0; i < sizeof(block); ++i)
            if (block[i] != 0xFF)
                return STORAGE_OCCUPIED;
    }
    return ERR_OK;
}

int storage_check_blank(void)
{
    if (atomic_flag_test_and_set(&busy))
        return ERR_STATE;
    int rc = initialized ? wait_ready() : ERR_STATE;
    if (rc == ERR_OK)
        rc = check_blank();
    atomic_flag_clear(&busy);
    return rc;
}

#ifdef W25Q128_SELFTEST
/* 仅由独立测试固件在启动阶段调用，此时没有其他存储访问者。 */
const char *storage_boot_test(void)
{
    const uint16_t version = 0x5453;
    static const uint8_t pattern[] = {0x57, 0x32, 0x35, 0x51, 0x00, 0xFF, 0x55, 0xAA};
    uint8_t loaded[sizeof(pattern)];
    if (storage_init() != ERR_OK)
        return "storage:INIT_FAIL\n";
    int rc = storage_load(version, loaded, sizeof(loaded));
    if (rc == ERR_OK && memcmp(loaded, pattern, sizeof(pattern)) == 0)
        return "storage:PREVIOUS_RECORD_OK\n";
    if (rc != ERR_OK && rc != STORAGE_NO_RECORD)
        return "storage:READ_FAIL\n";

    /* 用单线读取确认两个完整扇区均为空白，包含记录页以外的字节。 */
    rc = storage_check_blank();
    if (rc != ERR_OK)
        return rc == STORAGE_OCCUPIED ? "storage:SKIP_OCCUPIED\n" : "storage:READ_FAIL\n";
    if (storage_save(version, pattern, sizeof(pattern)) != ERR_OK)
        return "storage:WRITE_VERIFY_FAIL\n";
    if (storage_load(version, loaded, sizeof(loaded)) != ERR_OK ||
        memcmp(loaded, pattern, sizeof(pattern)) != 0)
        return "storage:READBACK_FAIL\n";
    return "storage:WRITE_READ_OK\n";
}
#endif
