/* 用 C 实现打包与 protocol.test.js 相同的样例, 输出十六进制; 带参数 parse 时从 stdin 解析字节流 */
#include <stdio.h>
#include <string.h>
#include "rm_link_protocol.h"

static void hex(const uint8_t *b, size_t n) {
  for (size_t i = 0; i < n; i++) printf(i ? " %02X" : "%02X", b[i]);
  printf("\n");
}

int main(int argc, char **argv) {
  if (argc > 1 && strcmp(argv[1], "parse") == 0) {
    rml_parser_t p; rml_parser_init(&p);
    int c;
    while ((c = getchar()) != EOF) rml_parser_feed(&p, (uint8_t)c);
    printf("ok=%u crc8=%u crc16=%u\n", (unsigned)p.ok, (unsigned)p.crc8_err, (unsigned)p.crc16_err);
    return 0;
  }
  uint8_t buf[RML_MAX_FRAME];
  uint8_t seq = 0;
  size_t n;

  rml_heartbeat_t hb = {0x12345678u, 0, 0};
  n = rml_pack(buf, RML_CMD_HEARTBEAT, &hb, sizeof hb, seq++); hex(buf, n);

  rml_estop_t es = {1, 2};
  n = rml_pack(buf, RML_CMD_ESTOP, &es, sizeof es, seq++); hex(buf, n);

  rml_rc_input_t rc = {-120, 45, -1, 1, 0, RML_KEY_W | RML_KEY_SHIFT | RML_KEY_B, 0};
  n = rml_pack(buf, RML_CMD_RC_INPUT, &rc, sizeof rc, seq++); hex(buf, n);

  rml_chassis_cmd_t cc = {1, 0x03, 1500, -800, 3000, -17999, 1250, 60, 2, 0};
  n = rml_pack(buf, RML_CMD_CHASSIS_CMD, &cc, sizeof cc, seq++); hex(buf, n);

  rml_car_status_t cs = {2, 0x11, 24350, -32768, 32767, 8000, 9000, -4500, 300, 8, -5, 23};
  n = rml_pack(buf, RML_CMD_CAR_STATUS, &cs, sizeof cs, seq++); hex(buf, n);

  rml_link_status_t ls = {-55, 1, 1, 0, 65535, 12, 999, 15};
  n = rml_pack(buf, RML_CMD_LINK_STATUS, &ls, sizeof ls, seq++); hex(buf, n);

  rml_param_set_t ps = {1, -2000000000};
  n = rml_pack(buf, RML_CMD_PARAM_SET, &ps, sizeof ps, seq++); hex(buf, n);

  rml_ack_t ak = {0x0301, 7, 0};
  n = rml_pack(buf, RML_CMD_ACK, &ak, sizeof ak, seq++); hex(buf, n);

  /* 校验 rml_check_frame */
  if (!rml_check_frame(buf, n)) { fprintf(stderr, "check_frame failed\n"); return 1; }
  buf[8] ^= 1;
  if (rml_check_frame(buf, n)) { fprintf(stderr, "check_frame accepted corrupt\n"); return 1; }
  return 0;
}
