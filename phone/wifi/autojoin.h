#ifndef AUTOJOIN_H
#define AUTOJOIN_H
#include <stdint.h>
/*
 * davinci v10w (autojoin.c): why iOS does not join the network it knows at boot ("WIFI DIAG:" lines), wland joining
 * a visible network whose password is in the phone's keychain by itself ("WIFI AUTO:"), and a minimal DHCP of
 * wland's own when en0 still has no IPv4 30 s after a join. Secrets stay in wland's memory on the phone.
 */
void autojoin_poll(void);				/* from wland's idle loop, after bridge_poll */
void autojoin_rx(const uint8_t *frame, uint32_t len);	/* every Ethernet frame in (bridge.c) */
int autojoin_kc_main(int argc, char **argv);		/* `wland kc SSIDHEX...`: the keychain reader (a child) */
int wland_conf_active(void);				/* wland.c: wlan.conf or the remembered network is set */
#endif
