/*
 * hakios.ufshc_link.c: the link: the controller found on the PCI bus, register polls, UniPro attributes read by DME_GET, Hibern8 exit, the link looked at, and QEMU's controller enabled from reset.
 */
#include "hakios.ufshc_internal.h"
#include <kern/thread_call.h>
#include <sys/sysctl.h>

/* ---- own mode ---- */

/* the first UFSHCI on the PCI bus: its registers (BAR0), mapped, memory decoding and bus mastering on */
uint64_t
hc_pci_find(void)
{
	if (hakios_pci_init() != 0) {
		hc_say("ufs: own: no PCI bus\n");
		return 0;
	}
	for (unsigned i = 0; i < hakios_pci_count(); i++) {
		struct hakios_pci_dev *d = hakios_pci_device(i);
		uint32_t bar0, bar1;
		uint16_t cmd;

		if ((d->class_rev >> 8) != 0x010901 && !(d->vendor == 0x1b36 && d->device == 0x0013)) {
			continue;
		}
		hc_qemu_ufs = (d->vendor == 0x1b36 && d->device == 0x0013);
		bar0 = hakios_pci_cfg_read32(d, 0x10);
		bar1 = hakios_pci_cfg_read32(d, 0x14);
		cmd = hakios_pci_cfg_read16(d, 0x04);
		hc_say("ufs: own: PCI %02x:%02x.%x, %04x:%04x, class %06x: BAR0 %llx, %llu KB (its configuration space, at ECAM "
		    "offset %x: BAR0 %08x BAR1 %08x, command %04x)%s\n", d->bus, d->slot, d->func, d->vendor, d->device,
		    d->class_rev >> 8, d->bar_pa[0], d->bar_size[0] >> 10, (uint32_t)d->bus << 20 | (uint32_t)d->slot << 15 |
		    (uint32_t)d->func << 12, bar0, bar1, cmd, d->firmware ? "; the firmware's: left alone" : "");
		if (d->firmware || d->bar_pa[0] == 0 || (d->bar_flags[0] & HAKIOS_PCI_BAR_IO) || d->bar_size[0] < 0x200) {
			continue;
		}
		hakios_pci_enable(d, false);
		hc_base = hakios_pci_map_bar(d, 0, 0, d->bar_size[0] < UFSHC_SIZE ? d->bar_size[0] : UFSHC_SIZE);
		return hc_base != 0 ? d->bar_pa[0] : 0;
	}
	hc_say("ufs: own: no UFS host controller on the PCI bus (class 01/09/01)\n");
	return 0;
}

bool
hc_poll(uint32_t reg, uint32_t mask, uint32_t want, uint32_t ms)
{
	for (uint64_t t = mach_absolute_time(); hc_us_since(t) < ms * 1000ULL;) {
		if ((hc_read(reg) & mask) == want) {
			return true;
		}
		delay(10);
	}
	return (hc_read(reg) & mask) == want;
}

/*
 * A local UniPro/M-PHY attribute, read with DME_GET (UFSHCI 5.6.4): the only UIC command this
 * driver sends to a controller it did not enable itself, and it reads. 0: read, the value in *v.
 */
static int
hc_dme_get(uint16_t attr, uint16_t sel, uint32_t *v)
{
	uint32_t result;

	if ((hc_read(UFSHC_HCS) & HCS_UCRDY) == 0) {
		return EBUSY;
	}
	hc_write(UFSHC_IS, IS_UCCS);
	hc_write(UFSHC_UICCMDARG1, (uint32_t)attr << 16 | sel);
	hc_write(UFSHC_UICCMDARG2, 0);
	hc_write(UFSHC_UICCMDARG3, 0);
	hc_write(UFSHC_UICCMD, UIC_DME_GET);
	if (!hc_poll(UFSHC_IS, IS_UCCS, IS_UCCS, 100)) {
		return ETIMEDOUT;
	}
	result = hc_read(UFSHC_UICCMDARG2) & 0xff;
	*v = hc_read(UFSHC_UICCMDARG3);
	hc_write(UFSHC_IS, IS_UCCS);
	return result == 0 ? 0 : EIO;
}

/*
 * DME_HIBERNATE_EXIT (UIC 0x18): the link out of Hibern8, where ABL's shutdown left the Pixel 6a's (PixOS, "ABL's UFS
 * shutdown"; its own softer alternative, untested there). Only with ufs_native_h8exit=1 and a SoC that allows it.
 */
int
hc_h8_exit(void)
{
	uint32_t result;

	if ((hc_read(UFSHC_HCS) & HCS_UCRDY) == 0) {
		return EBUSY;
	}
	hc_write(UFSHC_IS, IS_UCCS);
	hc_write(UFSHC_UICCMDARG1, 0);
	hc_write(UFSHC_UICCMDARG2, 0);
	hc_write(UFSHC_UICCMDARG3, 0);
	hc_write(UFSHC_UICCMD, UIC_DME_HIBERNATE_EXIT);
	if (!hc_poll(UFSHC_IS, IS_UCCS, IS_UCCS, 500)) {
		return ETIMEDOUT;
	}
	result = hc_read(UFSHC_UICCMDARG2) & 0xff;
	hc_write(UFSHC_IS, IS_UCCS);
	return result == 0 ? 0 : EIO;
}

/*
 * ufs_h8=MS (own mode): MS milliseconds after the last request the link goes into Hibern8, and the next doorbell brings it
 * out first. Without it the link, the M-PHY and the flash's own interface run at full power all day: on the Galaxy S9 with
 * the screen dark that was more than half of what the phone took (1 January 2027, the PMIC's own meter: 652 mW on vdd_mldo with
 * the link up, 149 mW with it asleep, and 54 mW less on vdd_lldo2). Samsung's kernel does the same from its clock gating.
 *
 * The order is ufshcd's: DME_HIBERNATE_ENTER, then the PHY off; the PHY on, then DME_HIBERNATE_EXIT. The controller's clocks
 * stay on, so its registers can be read at any time. All of it with hc_lock held, which every doorbell is rung under. A
 * thread call looks whether the link has been idle long enough; it runs only while there are requests, never on an idle
 * phone. Anything that does not end as asked ends it for the boot: a sleep refused leaves the link up, as without ufs_h8=;
 * a link that does not come back in three tries refuses the request, as a dead controller does. 0: never.
 * kern.hakios.ufs_h8 is the same number (root may set it), kern.hakios.ufs_h8_stats what it did.
 */
#define H8_MS_MOST          10000
#define H8_TRIES            3
#define H8_DONE             (IS_UCCS | IS_UPMS | IS_UHXS | IS_UHES)
#define PA_PWRMODE          0x1571
static uint32_t h8_ms;
static bool h8_asleep, h8_armed, h8_broken;
static thread_call_t h8_call;
static uint64_t h8_last, h8_since, h8_sleeps, h8_slept_us, h8_wake_sum_us, h8_wake_max_us;
static uint32_t h8_mode;                        /* PA_PWRMode before the first sleep: every wake must find it again */

static bool
h8_uic(uint32_t command, uint32_t done)
{
	bool ok;

	hc_write(UFSHC_IS, H8_DONE);
	hc_write(UFSHC_UICCMDARG1, 0);
	hc_write(UFSHC_UICCMDARG2, 0);
	hc_write(UFSHC_UICCMDARG3, 0);
	hc_write(UFSHC_UICCMD, command);
	ok = hc_poll(UFSHC_IS, done, done, 500) && HCS_UPMCRS(hc_read(UFSHC_HCS)) == 1;
	hc_write(UFSHC_IS, H8_DONE);
	return ok;
}

static void
h8_arm(uint32_t ms)
{
	uint64_t deadline;

	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	h8_armed = true;
	thread_call_enter_delayed(h8_call, deadline);
}

/* the link out of Hibern8 if it is in it (hc_lock held). false: it did not come back */
static bool
h8_wake(void)
{
	uint64_t t = mach_absolute_time(), us;
	uint32_t tries = 0, mode = 0;
	bool phy, up = false;

	if (!h8_asleep) {
		return !h8_broken;
	}
	phy = hc_soc->h8_phy == NULL || hc_soc->h8_phy(false);
	while (!up && tries++ < H8_TRIES) {
		up = h8_uic(UIC_DME_HIBERNATE_EXIT, IS_UHXS);
	}
	h8_asleep = false;
	if (!up) {
		h8_broken = true;
		h8_ms = 0;
		hc_say("ufs: h8: THE LINK DID NOT COME BACK (the PHY %s, HCS %08x, IS %08x): no more requests\n",
		    phy ? "locked" : "not locked", hc_read(UFSHC_HCS), hc_read(UFSHC_IS));
		return false;
	}
	if (!phy || tries != 1 || hc_dme_get(PA_PWRMODE, 0, &mode) != 0 || mode != h8_mode) {
		h8_ms = 0;
		hc_say("ufs: h8: the link is back, but not as it was (the PHY %s, %u tries, power mode %x, %x before): "
		    "it stays up from now on\n", phy ? "locked" : "not locked", tries, mode, h8_mode);
	}
	us = hc_us_since(t);
	h8_slept_us += hc_us_since(h8_since) - us;
	h8_wake_sum_us += us;
	if (us > h8_wake_max_us) {
		h8_wake_max_us = us;
	}
	return true;
}

static void
h8_tick(__unused thread_call_param_t a, __unused thread_call_param_t b)
{
	uint64_t idle;

	lck_mtx_lock(&hc_lock);
	h8_armed = false;
	if (h8_ms == 0 || h8_asleep || !hc_in || hc_closed || hc_dead) {
		goto out;
	}
	idle = hc_us_since(h8_last) / 1000;
	if (idle < h8_ms) {
		h8_arm(h8_ms - (uint32_t)idle);
		goto out;
	}
	if (hc_in_flight != 0 || hc_read(UFSHC_UTRLDBR) != 0 || (hc_read(UFSHC_HCS) & HCS_UCRDY) == 0) {
		h8_arm(h8_ms);
		goto out;
	}
	if (!h8_uic(UIC_DME_HIBERNATE_ENTER, IS_UHES)) {
		h8_ms = 0;
		hc_say("ufs: h8: the link would not sleep (HCS %08x, IS %08x, after %llu sleeps): it stays up from now on\n",
		    hc_read(UFSHC_HCS), hc_read(UFSHC_IS), h8_sleeps);
		(void)h8_uic(UIC_DME_HIBERNATE_EXIT, IS_UHXS);  /* (should it have gone half way; refused if not) */
		goto out;
	}
	if (hc_soc->h8_phy != NULL) {
		(void)hc_soc->h8_phy(true);
	}
	h8_asleep = true;
	h8_since = mach_absolute_time();
	h8_sleeps++;
out:
	lck_mtx_unlock(&hc_lock);
}

/* before a doorbell (hc_lock held): the link up, and looked at again h8_ms from now */
bool
hc_h8_awake(void)
{
	bool up = h8_wake();

	h8_last = mach_absolute_time();
	if (up && h8_ms != 0 && !h8_armed) {
		h8_arm(h8_ms);
	}
	return up;
}

/* the controller given back: the link up, and no more sleep (hc_lock held, or the other processors stopped) */
void
hc_h8_end(void)
{
	h8_ms = 0;
	(void)h8_wake();
}

/* own mode is up: from here on the link may sleep */
void
hc_h8_start(void)
{
	uint32_t ms = hc_soc->h8_idle_ms;

	(void)PE_parse_boot_argn("ufs_h8", &ms, sizeof(ms));
	if (hc_soc->h8_idle_ms == 0 || hc_dead) {
		return;                         /* (a SoC whose PHY this kernel does not know how to put to sleep) */
	}
	lck_mtx_lock(&hc_lock);
	if (h8_call == NULL && hc_dme_get(PA_PWRMODE, 0, &h8_mode) == 0) {
		h8_call = thread_call_allocate(h8_tick, NULL);
	}
	h8_last = mach_absolute_time();
	h8_ms = h8_call == NULL ? 0 : ms > H8_MS_MOST ? H8_MS_MOST : ms;
	if (h8_ms != 0 && !h8_armed) {
		h8_arm(h8_ms);
	}
	lck_mtx_unlock(&hc_lock);
	hc_say("ufs: h8: the link sleeps after %u ms without a request%s (power mode %x)\n", h8_ms, h8_ms == 0 ? ": never" : "",
	    h8_mode);
}

static int
h8_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	int ms = (int)h8_ms, error = sysctl_io_number(req, ms, sizeof(ms), &ms, NULL);

	if (error != 0 || req->newptr == 0) {
		return error;
	}
	if (ms < 0 || ms > H8_MS_MOST) {
		return EINVAL;
	}
	lck_mtx_lock(&hc_lock);
	if (h8_call == NULL || h8_broken || !hc_in || hc_closed) {
		error = ENODEV;
	} else {
		h8_ms = (uint32_t)ms;
		error = hc_h8_awake() ? 0 : EIO;
	}
	lck_mtx_unlock(&hc_lock);
	return error;
}

static int
h8_stats_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
	char line[200];
	uint64_t slept, n;

	lck_mtx_lock(&hc_lock);
	slept = h8_slept_us + (h8_asleep ? hc_us_since(h8_since) : 0);
	n = h8_sleeps - h8_asleep;
	snprintf(line, sizeof(line), "%s; %llu sleeps, %llu ms in all; a wake %llu us on average, %llu at most%s",
	    h8_asleep ? "asleep" : "up", h8_sleeps, slept / 1000, n == 0 ? 0 : h8_wake_sum_us / n, h8_wake_max_us,
	    h8_broken ? "; BROKEN" : "");
	lck_mtx_unlock(&hc_lock);
	return SYSCTL_OUT(req, line, strlen(line) + 1);
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs_h8, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, h8_sysctl, "I",
    "the UFS link sleeps after this many ms without a request (0: never)");
SYSCTL_PROC(_kern_hakios, OID_AUTO, ufs_h8_stats, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0, h8_stats_sysctl, "A",
    "the UFS link's sleeps");

/*
 * The link look (ufs_native_step=2): the link as UEFI left it, from the host's own attributes (PA layer, UniPro 1.6): the
 * lanes there are, connected and active, the gears, the power mode and the HS series. The S9's
 * device tree asks for two lanes at HS-G3 (ufs,pmd-attr-lane, ufs,pmd-attr-gear) and Silicium's
 * UFS driver sets FAST mode, rate B (UfsDxe.h UFS_POWER_MODE, UFS_RATE). Only a link that is up
 * and has a lane each way is taken on; the rest is said.
 */
const char *
hc_link_look(void)
{
	static const struct {
		uint16_t attr;
		const char *name;
	} pa[] = {
		{ 0x1520, "PA_AvailTxDataLanes" }, { 0x1540, "PA_AvailRxDataLanes" }, { 0x1561, "PA_ConnectedTxDataLanes" },
		{ 0x1581, "PA_ConnectedRxDataLanes" }, { 0x1560, "PA_ActiveTxDataLanes" }, { 0x1580, "PA_ActiveRxDataLanes" },
		{ 0x1568, "PA_TxGear" }, { 0x1583, "PA_RxGear" }, { 0x1571, "PA_PWRMode" }, { 0x156a, "PA_HSSeries" },
		{ 0x1587, "PA_MaxRxHSGear" },
	};
	uint32_t v[sizeof(pa) / sizeof(pa[0])] = { 0 }, hcs = hc_read(UFSHC_HCS), failed = 0;

	for (unsigned i = 0; i < sizeof(pa) / sizeof(pa[0]); i++) {
		int e = hc_dme_get(pa[i].attr, 0, &v[i]);

		if (e != 0) {
			failed |= 1u << i;
		}
		hc_say("ufs: own: link: %-24s %04x: %s%u\n", pa[i].name, pa[i].attr, e == 0 ? "" : "NOT READ, ", e == 0 ? v[i] :
		    (uint32_t)e);
	}
	hc_say("ufs: own: link: HCS %08x (device %s, UIC %s); %u lanes each way connected (%u, %u), gear %u/%u, power mode "
	    "%02x (%s), series %s\n", hcs, (hcs & HCS_DP) ? "present" : "ABSENT", (hcs & HCS_UCRDY) ? "ready" : "NOT READY",
	    v[2] < v[3] ? v[2] : v[3], v[2], v[3], v[6], v[7], v[8], v[8] == 0x11 ? "FAST both ways" : v[8] == 0x22 ?
	    "SLOW both ways" : v[8] == 0x44 ? "FASTAUTO" : v[8] == 0x55 ? "SLOWAUTO" : "other", v[9] == 2 ? "B" : v[9] == 1 ?
	    "A" : "?");
	if ((hcs & HCS_DP) == 0) {
		return "no device present";
	}
	if (failed & (3u << 2)) {
		return hc_soc->may_enable ? NULL : "the connected lanes could not be read (DME_GET)";
	}
	if (v[2] == 0 || v[3] == 0) {
		return "no lane connected one way or the other: the link is down";
	}
	return NULL;
}

/* QEMU's alone: the controller enabled, the link started, a device present */
const char *
hc_enable_from_reset(void)
{
	hc_write(UFSHC_HCE, 1);
	if (!hc_poll(UFSHC_HCE, 1, 1, 100)) {
		return "HCE did not read 1";
	}
	if (!hc_poll(UFSHC_HCS, HCS_UCRDY, HCS_UCRDY, 100)) {
		return "not ready for a UIC command";
	}
	for (int tries = 1; tries <= 3; tries++) {
		uint32_t result;

		hc_write(UFSHC_IS, hc_read(UFSHC_IS));
		hc_write(UFSHC_UICCMDARG1, 0);
		hc_write(UFSHC_UICCMDARG2, 0);
		hc_write(UFSHC_UICCMDARG3, 0);
		hc_write(UFSHC_UICCMD, UIC_LINK_STARTUP);
		if (!hc_poll(UFSHC_IS, IS_UCCS, IS_UCCS, 500)) {
			hc_say("ufs: own: DME_LINKSTARTUP %d: no completion\n", tries);
			continue;
		}
		result = hc_read(UFSHC_UICCMDARG2) & 0xff;
		hc_write(UFSHC_IS, IS_UCCS);
		hc_say("ufs: own: DME_LINKSTARTUP %d: result %u, HCS %08x\n", tries, result, hc_read(UFSHC_HCS));
		if (result == 0 && hc_poll(UFSHC_HCS, HCS_DP, HCS_DP, 500)) {
			return NULL;
		}
	}
	return "the link did not start, or no device came up";
}
