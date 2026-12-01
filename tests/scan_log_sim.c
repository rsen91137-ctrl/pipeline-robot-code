// 主机端测试: SD卡记录模块 Scan_Log 用一个假的sd_storage代替真卡
// 编译: gcc -O1 -Wno-misleading-indentation -I"Robot Project/RM开发板A型/User" tests/scan_log_sim.c "Robot Project/RM开发板A型/User/Scan_Log.c" -o scan_log_sim
// 检查: 文件编号接着卡上已有的往下排 / 内存满了写卡 / 每行格式 / 写卡出错后开新文件继续记 / 测距结束后关闭文件
#include "Scan_Log.h"
#include "sd_storage.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---------------- 假的时钟 ---------------- */
static uint32_t now_ms = 0;
uint32_t HAL_GetTick(void) { return now_ms; }

/* ---------------- 假的SD卡 ---------------- */
#define MAX_FILES 32
static char names[MAX_FILES][16];
static char *data[MAX_FILES];
static size_t size[MAX_FILES], synced[MAX_FILES];
static int nfiles = 0, card_present = 1, prepared = 0, open_file = -1, open_write = 0, fault = 0;
static char mem[SD_CARD_MEMORY_CAPACITY_BYTES];
static uint32_t pending = 0;
static int fail_write_after = -1; // 第几次写卡时出错 -1不出错
static int writes = 0;

static int find(const char *n) { for (int i = 0; i < nfiles; i++) if (!strcmp(names[i], n)) return i; return -1; }
static void add_file(const char *n) { strcpy(names[nfiles], n); data[nfiles] = calloc(1, 1 << 24); size[nfiles] = synced[nfiles] = 0; nfiles++; }

SD_Card_Result SD_Card_Prepare_For_Use(void) { if (!card_present) return SD_CARD_NO_CARD; prepared = 1; return SD_CARD_OK; }
SD_Card_Result SD_Card_Create_New_File(const char *n) {
    if (fault) return SD_CARD_NEED_RESET; if (!prepared) return SD_CARD_NOT_PREPARED; if (open_file >= 0) return SD_CARD_FILE_ALREADY_OPEN;
    if (find(n) >= 0) return SD_CARD_FILE_ALREADY_EXISTS;
    add_file(n); open_file = nfiles - 1; open_write = 1; pending = 0; return SD_CARD_OK; }
SD_Card_Result SD_Card_Open_File_To_Read_Data(const char *n) {
    if (fault) return SD_CARD_NEED_RESET; if (open_file >= 0) return SD_CARD_FILE_ALREADY_OPEN;
    int i = find(n); if (i < 0) return SD_CARD_FILE_NOT_FOUND; open_file = i; open_write = 0; return SD_CARD_OK; }
SD_Card_Result SD_Card_Add_One_Line_To_Memory(const char *t) {
    if (fault) return SD_CARD_NEED_RESET; if (open_file < 0 || !open_write) return SD_CARD_NO_FILE_OPEN;
    size_t l = strlen(t); if (pending + l + 2 > sizeof(mem)) return SD_CARD_MEMORY_BUFFER_FULL;
    memcpy(mem + pending, t, l); mem[pending + l] = '\r'; mem[pending + l + 1] = '\n'; pending += l + 2; return SD_CARD_OK; }
SD_Card_Result SD_Card_Write_Memory_Data_To_File(void) {
    if (fault) return SD_CARD_NEED_RESET; if (open_file < 0 || !open_write) return SD_CARD_NO_FILE_OPEN;
    if (fail_write_after >= 0 && writes++ == fail_write_after) { fault = 1; return SD_CARD_FILE_SYSTEM_ERROR; }
    memcpy(data[open_file] + size[open_file], mem, pending); size[open_file] += pending; pending = 0; return SD_CARD_OK; }
SD_Card_Result SD_Card_Save_All_Data_To_Card(void) { SD_Card_Result r = SD_Card_Write_Memory_Data_To_File(); if (r == SD_CARD_OK) synced[open_file] = size[open_file]; return r; }
SD_Card_Result SD_Card_Save_And_Close_File(void) {
    if (open_file < 0) return SD_CARD_NO_FILE_OPEN;
    if (open_write) { SD_Card_Result r = SD_Card_Save_All_Data_To_Card(); if (r != SD_CARD_OK) return r; }
    open_file = -1; return SD_CARD_OK; }
SD_Card_Result SD_Card_Give_Up_Unsaved_Data_And_Reset(void) {
    if (open_file >= 0) size[open_file] = synced[open_file]; // 没保存的部分丢掉
    open_file = -1; pending = 0; fault = 0; prepared = 0; return SD_CARD_OK; }

/* ---------------- 测试 ---------------- */
static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { failures++; printf("失败: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t seq = 0;
static void feed(int n, int active) {   // 每毫秒一个测点
    for (int i = 0; i < n; i++) {
        Struct_Scan_Record r = {0};
        r.Sequence = ++seq; r.Time_ms = now_ms; r.Time_us = 250; r.Theta = (uint16_t)(seq * 327);
        r.Rho1_um = (uint16_t)(35000 + seq % 30000); r.Rho2_um = (seq % 50 == 0) ? 0 : 50000; r.X_m = 0.001f * (float)seq - 1.0f;
        Scan_Log_Add_Record(&r);
        Scan_Log_Process((uint8_t)active);
        now_ms++;
    }
}
static int count_lines(int f) { int n = 0; for (size_t i = 0; i < size[f]; i++) if (data[f][i] == '\n') n++; return n; }

int main(void) {
    char line[SCAN_LOG_LINE_MAX];
    Struct_Scan_Log_Status st;

    // 1. 单行格式
    Struct_Scan_Record r = {12345, 3723456, 789, 32768, 64998, 0, -0.0125f};
    Scan_Log_Format_Line(&r, line);
    CHECK(!strcmp(line, "12345,3723.456789,180.000,64.998,,-0.012500"), "格式 %s", line);
    Struct_Scan_Record r2 = {1, 5, 0, 65535, 35, 1, 123.456789f};
    Scan_Log_Format_Line(&r2, line);
    CHECK(!strncmp(line, "1,0.005000,359.995,0.035,0.001,123.4567", 39), "格式 %s", line);
    printf("格式示例: %s\n", line);

    // 2. 卡上已有7个文件 新文件应为SCAN0008.CSV
    for (int i = 1; i <= 7; i++) { char n[16]; sprintf(n, "SCAN%04d.CSV", i); add_file(n); }
    Scan_Log_Process(1);                      // 准备卡
    feed(5000, 1);                            // 5秒测距
    Scan_Log_Get_Status(&st);
    CHECK(st.State == SCAN_LOG_RECORDING && st.File_Index == 8, "第一个文件 状态%d 编号%u", st.State, st.File_Index);
    CHECK(!strcmp(names[open_file], "SCAN0008.CSV"), "文件名 %s", names[open_file]);

    // 3. 停止测距 1秒没新点后关闭文件 文件里应有表头+5000行 每秒保存过
    feed(50, 0);                              // 停止后还有零星测点进来
    for (int i = 0; i < 1100; i++) { Scan_Log_Process(0); now_ms++; }
    Scan_Log_Get_Status(&st);
    int f8 = find("SCAN0008.CSV");
    CHECK(st.State == SCAN_LOG_READY && open_file < 0, "测距结束后应关闭文件 状态%d", st.State);
    CHECK(count_lines(f8) == 5051, "SCAN0008行数 %d (应为1+5050)", count_lines(f8));
    CHECK(!strncmp(data[f8], "seq,time_s,angle_deg,rho1_mm,rho2_mm,x_m\r\n1,", 44), "表头");

    // 4. 下一次测距开SCAN0009 中途写卡出错 -> 放弃当前文件 2秒后开SCAN0010继续记
    fail_write_after = writes + 3;
    feed(8000, 1);
    Scan_Log_Get_Status(&st);
    int f9 = find("SCAN0009.CSV"), f10 = find("SCAN0010.CSV");
    CHECK(f9 >= 0 && f10 >= 0, "出错后应开新文件 f9=%d f10=%d", f9, f10);
    CHECK(st.Faults == 1 && st.State == SCAN_LOG_RECORDING && st.File_Index == 10, "故障%u 状态%d 编号%u", st.Faults, st.State, st.File_Index);
    CHECK(st.Records_Not_Logged < 5, "卡没问题时 出错后应马上开新文件 没记下的点 %u", st.Records_Not_Logged);
    printf("出错恢复: SCAN0009 %d行 SCAN0010 %d行(未关闭 只算已写进卡的) 没记下 %u 点\n", count_lines(f9), count_lines(f10), st.Records_Not_Logged);

    // 5. 拔卡: 写卡失败 -> 没卡时每2秒试一次 插回后开新文件
    fail_write_after = writes; card_present = 0;
    feed(3000, 1);
    Scan_Log_Get_Status(&st);
    CHECK(st.State == SCAN_LOG_NO_CARD, "拔卡后状态%d", st.State);
    card_present = 1;
    feed(3000, 1);
    Scan_Log_Get_Status(&st);
    CHECK(st.State == SCAN_LOG_RECORDING && st.File_Index == 11, "插卡后 状态%d 编号%u", st.State, st.File_Index);

    // 6. 每一行都能解析成6个字段
    int bad = 0, total = 0;
    for (int f = 7; f < nfiles; f++) {
        char *p = data[f], *end = data[f] + size[f];
        while (p < end) { char *e = memchr(p, '\n', (size_t)(end - p)); if (!e) { bad++; break; }
            int commas = 0; for (char *q = p; q < e; q++) commas += (*q == ',');
            if (commas != 5) bad++; total++; p = e + 1; }
    }
    CHECK(bad == 0, "格式错的行 %d", bad);
    Scan_Log_Get_Status(&st);
    printf("共 %d 行 已记录 %u 点 没记下 %u 点 故障 %u 次\n", total, st.Records_Logged, st.Records_Not_Logged, st.Faults);
    printf(failures ? "有 %d 项失败\n" : "全部通过\n", failures);
    return failures != 0;
}
