#include <SD.h>
#include <atomic>
#include <cstdarg>
#include <cstdio>

// Host printf accepts long long, masking an argument mismatch on Teensy.
static int checkedPrint(char *dst, size_t capacity, const char *format, ...) {
  assert(!strstr(format, "%llu"));
  va_list args;
  va_start(args, format);
  int n = vsnprintf(dst, capacity, format, args);
  va_end(args);
  return n;
}
#define snprintf checkedPrint
#include "ground_station_service/sd_file_service.cpp"
#undef snprintf

bool isFlightLocked() { return true; }
bool loggerSdReady() { return true; }
void flushLogger() {}
bool runStorageOperation(StorageOperation op, void *ctx) { return op(ctx); }

static void expect(const char *request, const char *expected) {
  char line[64], reply[SD_FILE_RESPONSE_SIZE];
  strcpy(line, request);
  handleSdFileCommand(line, reply, sizeof(reply));
  assert(!strcmp(reply, expected));
}

int main() {
  SD.length = UINT64_MAX;
  expect("SD LIST 1 2f", "@COFLY\t1\tSD_BEGIN\n");
  for (int i = 0; i < 2; ++i)  // Retrying NEXT must not skip an entry.
    expect("SD NEXT 2", "@COFLY\t2\tSD_ENTRY\t61\t18446744073709551615\t2026-01-01T00:00:00\tFILE\n");
  expect("SD NEXT 3", "@COFLY\t3\tSD_ENTRY\t62\t0\t-\tDIR\n");
  expect("SD NEXT 4", "@COFLY\t4\tSD_END\n");
  expect("SD OPEN 5 2f61", "@COFLY\t5\tSD_OPEN\t18446744073709551615\n");
  SD.length = 3;
  expect("SD OPEN 6 2f61", "@COFLY\t6\tSD_OPEN\t3\n");
  expect("SD READ 7 0 2", "@COFLY\t7\tSD_DATA\t0\t6162\t9e83486d\n");
  expect("SD READ 8 2", "@COFLY\t8\tSD_DATA\t2\t63\t06b9df6f\n");
  expect("SD READ 9 3", "@COFLY\t9\tSD_EOF\t3\t352441c2\n");
  expect("SD CANCEL 10", "@COFLY\t10\tSD_CANCEL\n");
  assert(!sdFileSessionActive());
  puts("OK SD file service: 64-bit sizes, listing, retry, read offsets and CRC");
}
