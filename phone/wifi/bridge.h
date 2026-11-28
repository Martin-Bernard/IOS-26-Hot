#ifndef BRIDGE_H
#define BRIDGE_H
int bridge_open(void);		/* /dev/wlan (kernel en0 + wifid): 0, or -1 (then wland keeps its own utun) */
void bridge_poll(void);		/* from the idle loop */
int bridge_active(void);
extern int bridge_joins;	/* wifid has asked for a network: wland's wlan.conf join stands down */
extern int bridge_wifid_join;	/* a join asked by wifid has succeeded, this boot */
extern int bridge_left;		/* wifid has asked to leave a network that was joined or being joined */
int known_load(char ssid[33], char pmk_hex[65]);	/* the network iOS joined before (bridge.c): 1, or 0 */
void known_save(void);		/* the network joined now: SSID + PMK, root 0600 (v9; v10w: also after wland's own join) */
extern unsigned bridge_n_scan, bridge_n_join, bridge_n_leave, bridge_n_tx;	/* wifid's requests, en0's frames out */
#endif
