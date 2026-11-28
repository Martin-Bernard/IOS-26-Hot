/*
 * Host test of gnss.c (gps1): a fake modem answers the QMI LOC requests and sends the indications a real engine
 * sends (satellites, NMEA, position), with a synthetic position that is NOT anyone's: 10.123456 N 20.654321 E.
 * Build (macOS runner or Linux): cc -O1 -Wall -Wextra -Wno-unused-parameter -DGNSS_OFF_FILE='"/nonexistent/gnss.off"' \
 *   -o /tmp/test-gnss test-gnss.c gnss.c qmi.c -lm
 * The run prints GNSS_TEST_OK at the end; the CI greps it, the "GPS: " milestones, and that the synthetic position
 * never appears with more than one decimal (no "10.12", "20.65", raw "1007.4" / "02039.2").
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "gnss.h"
#include "qmi.h"

static uint64_t now_ms;
uint64_t link_ms(void) { return now_ms; }

static uint8_t last[512];
static uint32_t last_len, sent;
static uint32_t sent_node, sent_port, sent_src;

int qrtr_send(uint32_t type, uint32_t src_port, uint32_t dst_node, uint32_t dst_port, const void *payload, uint32_t len)
{
	assert(type == QRTR_TYPE_DATA && len <= sizeof(last));
	memcpy(last, payload, len);
	last_len = len;
	sent++;
	sent_node = dst_node;
	sent_port = dst_port;
	sent_src = src_port;
	return 0;
}

static struct qrtr_hdr from_loc = { 1, QRTR_TYPE_DATA, 0, 0x4f, 0, 0, QRTR_NODE_APPS, GNSS_PORT };

static void deliver(struct qmi_buf *q)
{
	size_t n = qmi_finish(q);
	assert(n);
	gnss_handle(&from_loc, q->b, (uint32_t)n);
}

static struct qmi_msg req;

/* poll until wland sends a request; returns its message id */
static uint16_t next_request(void)
{
	uint32_t before = sent;
	for (int i = 0; i < 100 && sent == before; i++) {
		gnss_poll();
		if (sent == before)
			now_ms += 10;
	}
	assert(sent == before + 1);
	assert(sent_node == 0 && sent_port == 0x4f && sent_src == GNSS_PORT);
	assert(!qmi_parse(last, last_len, &req) && req.type == QMI_REQUEST);
	return req.id;
}

static void respond(uint16_t id, uint16_t result)
{
	struct qmi_buf q;
	qmi_start(&q, QMI_RESPONSE, req.txn, id);
	qmi_tlv_result(&q, result, result ? 0x1a : 0);
	deliver(&q);
}

static void indicate_u32(uint16_t id, uint32_t status, int with_value, uint32_t value)
{
	struct qmi_buf q;
	qmi_start(&q, QMI_INDICATION, 0, id);
	qmi_tlv_u32(&q, 1, status);
	if (with_value)
		qmi_tlv_u32(&q, 0x10, value);
	deliver(&q);
}

static void nmea(const char *s)
{
	struct qmi_buf q;
	qmi_start(&q, QMI_INDICATION, 0, 0x26);
	qmi_tlv(&q, 1, s, (uint16_t)strlen(s));
	deliver(&q);
}

static void sv_entry(uint8_t *e, uint32_t sys, uint16_t id, float snr)
{
	uint32_t valid = 0xff, status = 2;
	float elev = 40.f, az = 120.f;
	memset(e, 0, 28);
	memcpy(e, &valid, 4);
	memcpy(e + 4, &sys, 4);
	memcpy(e + 8, &id, 2);
	e[10] = 1;
	memcpy(e + 11, &status, 4);
	memcpy(e + 16, &elev, 4);
	memcpy(e + 20, &az, 4);
	memcpy(e + 24, &snr, 4);
}

int main(void)
{
	setvbuf(stdout, NULL, _IONBF, 0);
	gnss_poll();				/* no LOC service yet */
	gnss_on_server(QRTR_TYPE_NEW_SERVER, 0x2, 0x101, 0, 0x30);
	gnss_on_server(QRTR_TYPE_NEW_SERVER, 0x10, 0x2, 0, 0x4f);
	now_ms = 23400;

	/* 1. register events: mask = position | satellites | NMEA | engine | session */
	assert(next_request() == 0x21);
	uint16_t l = 0;
	const uint8_t *p = qmi_get(&req, 1, &l);
	uint64_t mask = 0;
	assert(p && l == 8);
	memcpy(&mask, p, 8);
	assert(mask == 0x187);
	respond(0x21, 0);
	/* 2. engine lock: the modem says MI -> wland unlocks */
	assert(next_request() == 0x3B);
	respond(0x3B, 0);
	indicate_u32(0x3B, 0, 1, 2);
	assert(next_request() == 0x3A);
	uint32_t v = 0;
	assert(!qmi_get_u32(&req, 1, &v) && v == 1);
	respond(0x3A, 0);
	indicate_u32(0x3A, 0, 0, 0);
	/* 3. operation mode standalone; its indication comes BEFORE the response */
	assert(next_request() == 0x4A);
	assert(!qmi_get_u32(&req, 1, &v) && v == 4);
	indicate_u32(0x4A, 0, 0, 0);
	respond(0x4A, 0);
	/* 4. NMEA types: no indication at all -> 5 s timeout, then on */
	assert(next_request() == 0x3F);
	respond(0x3F, 0);
	now_ms += 5100;
	/* 5. start: first refused (QMI error), retried 30 s later, then ok */
	assert(next_request() == 0x22);
	uint8_t sid = 0;
	assert(!qmi_get_u8(&req, 1, &sid) && sid == 1);
	assert(!qmi_get_u32(&req, 0x10, &v) && v == 1);
	assert(!qmi_get_u32(&req, 0x12, &v) && v == 1);
	assert(!qmi_get_u32(&req, 0x13, &v) && v == 1000);
	respond(0x22, 1);
	uint32_t before = sent;
	now_ms += 20000;
	gnss_poll();
	assert(sent == before);			/* not before 30 s */
	now_ms += 10000;
	assert(next_request() == 0x22);
	respond(0x22, 0);
	uint64_t t_start = now_ms;

	/* the engine talks */
	indicate_u32(0x2B, 1, 0, 0);
	{
		struct qmi_buf q;
		qmi_start(&q, QMI_INDICATION, 0, 0x2C);
		qmi_tlv_u32(&q, 1, 1);
		qmi_tlv_u8(&q, 0x10, 1);
		deliver(&q);
	}
	now_ms += 4000;
	nmea("$GPGGA,101500.00,,,,,0,00,99.9,,,,,,*48\r\n");
	nmea("$GPRMC,101500.00,V,,,,,,,281126,,,N*7A\r\n");
	{
		uint8_t list[1 + 3 * 28];
		list[0] = 3;
		sv_entry(list + 1, 1, 12, 31.f);	/* GPS 12 */
		sv_entry(list + 29, 5, 5, 28.f);	/* GLONASS 5 */
		sv_entry(list + 57, 2, 3, 0.f);		/* Galileo 3: listed, not heard */
		struct qmi_buf q;
		qmi_start(&q, QMI_INDICATION, 0, 0x25);
		qmi_tlv_u8(&q, 1, 0);
		qmi_tlv(&q, 0x10, list, sizeof(list));
		deliver(&q);
	}
	nmea("$GPGSV,2,1,05,12,40,120,31,07,10,045,,15,55,300,22,20,05,010,*70\r\n");
	nmea("$GPGSV,2,2,05,24,30,200,*44\r\n");
	nmea("$GLGSV,1,1,01,05,40,120,28*5A\r\n");
	{	/* position report in progress (intermediate), then an unknown indication */
		struct qmi_buf q;
		qmi_start(&q, QMI_INDICATION, 0, 0x24);
		qmi_tlv_u32(&q, 1, 1);
		qmi_tlv_u8(&q, 2, 1);
		deliver(&q);
		qmi_start(&q, QMI_INDICATION, 0, 0x28);
		qmi_tlv_u32(&q, 0x10, 7);
		deliver(&q);
	}
	now_ms = t_start + 30000;
	gnss_poll();				/* first summary */
	assert(!gnss_last_fix.valid);

	/* a fix (synthetic position, nobody's) */
	now_ms = t_start + 59000;
	nmea("$GPGGA,101535.00,1007.40736,N,02039.25926,E,1,07,1.1,213.0,M,47.0,M,,*6B\r\n");
	{
		double lat = 10.123456, lon = 20.654321;
		float hunc = 12.5f, alt = 213.4f;
		uint64_t utc = 1795860935000ull;
		uint8_t used[1 + 7 * 2] = { 7 };
		struct qmi_buf q;
		qmi_start(&q, QMI_INDICATION, 0, 0x24);
		qmi_tlv_u32(&q, 1, 0);
		qmi_tlv_u8(&q, 2, 1);
		qmi_tlv(&q, 0x10, &lat, 8);
		qmi_tlv(&q, 0x11, &lon, 8);
		qmi_tlv(&q, 0x12, &hunc, 4);
		qmi_tlv(&q, 0x1B, &alt, 4);
		qmi_tlv(&q, 0x25, &utc, 8);
		qmi_tlv(&q, 0x2C, used, sizeof(used));
		deliver(&q);
	}
	assert(gnss_last_fix.valid && gnss_last_fix.lat == 10.123456 && gnss_last_fix.sats_used == 7);
	now_ms = t_start + 60000;
	gnss_poll();				/* summary with the fix, rounded */
	now_ms += 11000;
	gnss_poll();				/* fix lost */
	gnss_on_server(QRTR_TYPE_DEL_SERVER, 0x10, 0x2, 0, 0x4f);
	printf("GNSS_TEST_OK\n");
	return 0;
}
