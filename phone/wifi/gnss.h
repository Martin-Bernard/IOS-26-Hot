/*
 * gnss: the modem's GNSS engine through QMI LOC (service 0x10), davinci (SM7150) gps1.
 * The MPSS that wland boots for the Wi-Fi also runs the GNSS engine; wland is its QMI client on port GNSS_PORT.
 */
#ifndef GNSS_H
#define GNSS_H
#include <stddef.h>
#include <stdint.h>
#include "link.h"

#define GNSS_SERVICE	0x10	/* QMI LOC (libqmi qmi-service-loc.json; gpsd driver_pds.c QMI_PDS_SERVICE_ID) */
#define GNSS_PORT	0x22	/* our client port (0x10 rmtfs, 0x11 pd-mapper, 0x12 tftp, 0x20 wlfw, 0x21 servreg) */

/* every NEW_SERVER / DEL_SERVER from the modem (all services: the list is printed for diagnosis) */
void gnss_on_server(uint32_t cmd, uint32_t service, uint32_t instance, uint32_t node, uint32_t port);
/* QRTR data for GNSS_PORT */
void gnss_handle(const struct qrtr_hdr *h, const uint8_t *d, uint32_t n);
/* from the link's idle hook: requests, timeouts, summary lines */
void gnss_poll(void);

/* gps2: UTC time (ms since 1970) read from an NTP server's answer seen by the bridge; injected into the engine */
void gnss_ntp_time(uint64_t utc_ms);
#ifdef GNSS_NETPOS_TEST
/* host test only: what the network position fetch would have returned (ok = 0: failed) */
void gnss_test_netpos(int ok, double lat, double lon);
/* host test only: what the XTRA fetch would have returned (NULL: failed) */
void gnss_test_xtra(const uint8_t *d, size_t n);
#endif

/* the last fix, full precision, in memory only (never printed, never written): for a later feeder to iOS */
struct gnss_fix {
	int valid;			/* 1 = a fix (session status success) */
	double lat, lon;		/* degrees */
	float hunc_m, alt_m, speed_mps, heading_deg;
	unsigned sats_used;
	uint64_t utc_ms;		/* 0 if the report had no time */
	uint64_t at_ms;			/* link_ms() when received */
};
extern struct gnss_fix gnss_last_fix;

#endif
