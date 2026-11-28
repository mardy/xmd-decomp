#include "revolution/KPAD.h"
#include "revolution/math.h"
#include <revolution/os/OSAssert.h>
#include "../wpad/WPAD.h"

typedef struct KMPLSChannel {
	KPADMPStatus			mpStatus;			// size 0x03c, offset 0x000
	Vec						at_0x03c;			// size 0x00c, offset 0x03c
	Vec						at_0x048;			// size 0x004, offset 0x048
	f32						at_0x054;			// size 0x004, offset 0x054
	f32						at_0x058;			// size 0x004, offset 0x058
	f32						at_0x05c;			// size 0x004, offset 0x05c
	KPADMPDir				dir;				// size 0x024, offset 0x060
	KPADMPDir				dirReviseBase;		// size 0x024, offset 0x084
	f32						dirMag;				// size 0x004, offset 0x0a8
	f32						at_0x0ac;			// size 0x004, offset 0x0ac
	f32						at_0x0b0;			// size 0x004, offset 0x0b0
	f32						at_0x0b4;			// size 0x004, offset 0x0b4
    /* 0x0B8 */ u8 calibrating;
    /* 0x0B9 */ u8 dampenXCount;
    /* 0x0BA */ u8 dampenYCount;
    /* 0x0BB */ u8 dampenZCount;
    /* 0x0BC */ u8 unitNo;
    /* 0x0BD */ u8 zeroPlayEnabled;
    /* 0x0BE */ u8 zeroDriftEnabled;
    /* 0x0BF */ u8 dirReviseEnabled;
    /* 0x0C0 */ u8 accReviseEnabled;
    /* 0x0C1 */ u8 dpdReviseEnabled;
    /* 0x0C2 */ s8 wpadCBStatus;
    /* 0x0C3 */ u8 _C3; /* padding */
    /* 0x0C4 */ f32 at_0x0c4;
    /* 0x0C8 */ f32 zeroPlayParam;
    /* 0x0CC */ f32 zeroDriftParam1;
    /* 0x0D0 */ s32 zeroDriftParam2;
    /* 0x0D4 */ f32 zeroDriftParam3;
    /* 0x0D8 */ f32 dirReviseParam;
    /* 0x0DC */ Vec2 accReviseParam;
    /* 0x0E4 */ f32 dpdReviseParam;
    /* 0x0E8 */ f32 at_0x0e8;
    /* 0x0EC */ f32 at_0x0ec;
    /* 0x0F0 */ f32 dirRevised;
    /* 0x0F4 */ f32 accRevised;
    /* 0x0F8 */ f32 dpdRevised;
    /* 0x0FC */ f32 _FC;
    /* 0x100 */ BOOL aimingModeEnabled;
    /* 0x104 */ f32 sensorHeight;
    /* 0x108 */ f64 highPitchScale;
    /* 0x110 */ f64 highYawScale;
    /* 0x118 */ f64 highRollScale;
    /* 0x120 */ f64 lowPitchScale;
    /* 0x128 */ f64 lowYawScale;
    /* 0x130 */ f64 lowRollScale;
    /* 0x138 */ WPADMplsCalibration mplsCalibHigh;
    /* 0x154 */ WPADMplsCalibration mplsCalibLow;
    /* 0x170 */ Vec fxyz;
    /* 0x17C */ u32 at_0x17c;
    /* 0x180 */ s32 at_0x180[256];
    /* 0x580 */ s32 at_0x580[256];
    /* 0x980 */ s32 at_0x980[256];
    /* 0xD80 */ f64 _D80[3];
    /* 0xD98 */ KPADUnifiedWpadStatus* ringBuf;
    /* 0xD9C */ KPADUnifiedWpadStatus* ringBufEx;
    /* 0xDA0 */ u32 ringBufExLen;
    /* 0xDA4 */ Vec degreeMag;
} KMPLSChannel;

typedef struct KMPLSWork {
    /* 0x00 */ f32 dampLimit;
    /* 0x04 */ KPADMplsSamplingCallback samplingCb;
    /* 0x08 */ KMPLSChannel channels[WPAD_MAX_CONTROLLERS];
} KMPLSWork;

// .data
static s32 mpls_assign_deg[3][3] =
{
	{1600, 1600, 1600},
	{1600, 1600, 1600},
	{1600, 1600, 1600}
};

static s32 mpls_assign_ct[3][3] =
{
	{0x007fffff, 0x007fffff, 0x007fffff},
	{0x007fffff, 0x007fffff, 0x007fffff},
	{0x007fffff, 0x007fffff, 0x007fffff}
};

KMPLSWork* kmpls;

#define M_TAU 6.283185307179586

void KMPLSStartCalibration(s32 chan);

void wpad_callback_func(s32 chan, s32 result) {
    KMPLSChannel* p = &kmpls->channels[chan];

    if (kmpls == NULL) {
        return;
    }

    if (result == WPAD_ERR_NONE) {
        p->wpadCBStatus = 1;
    } else {
        p->wpadCBStatus = -1;
    }
}

static void reset_calibration(s32 chan) {
    KMPLSChannel* p = &kmpls->channels[chan];
    u32 idx;

    if (kmpls == NULL) {
        return;
    }

    idx = (p->at_0x17c + 255) % 256;
    p->at_0x180[idx] = p->at_0x580[idx] = p->at_0x980[idx] = 0x80000000;
    p->at_0x0ec = 0.0f;
}

void work_calibration(s32 chan) {
    KMPLSChannel* p = &kmpls->channels[chan];

    if (kmpls == NULL) {
        return;
    }

    if (p->wpadCBStatus == 0) {
        reset_calibration(chan);
    } else if (p->wpadCBStatus < 0) {
        p->wpadCBStatus = 0;
        WPADiControlMpls(chan, 0x80, wpad_callback_func);
    } else if (p->at_0x0ec == 1.0f) {
        if (p->at_0x0c4 <= 0.01f) {
            p->calibrating = 0;
        } else {
            p->wpadCBStatus = 0;
            WPADiControlMpls(chan, 0x80, wpad_callback_func);
            p->at_0x0c4 -= 0.01f;
            reset_calibration(chan);
        }
    }
}

BOOL KMPLSIsInit(void) {
#ifdef DECOMP_MATCH
    f64 dzero = 0.0;
    f64 done = 1.0;
    f64 d360 = 360.0;
    f64 cvt = 4503601774854144.0;
    f32 half = 0.5f;
    f32 _003 = 0.03f;
    f32 minus_one = -1.0f;
#endif
    return kmpls != NULL;
}

void KMPLSShutdown(void) {
    kmpls = NULL;
}

void dpd_revise_scale(s32 chan) {
    f32 x = 0.0f;
    f32 y;
    f32 scale;
    f32 sx, sy;

    if (kmpls == NULL) {
        return;
    }

    if (kmpls->channels[chan].aimingModeEnabled) {
        if (WPAD_SENSOR_BAR_POS_TOP == WPADGetSensorBarPosition()) {
            y = -0.2f;
        } else {
            y = 0.2f;
        }
    } else {
        y = -kmpls->channels[chan].sensorHeight;
    }

    sx = 1.0f;
    sy = 0.75f;
    scale = sqrt(sx * sx + sy * sy);

    if (x < 0.0f) {
        sx += x;
    } else {
        sx -= x;
    }

    if (y < 0.0f) {
        sy += y;
    } else {
        sy -= y;
    }

    kmpls->channels[chan]._FC = scale / ((sx < sy) ? sx : sy);
}

f32 move_mpls_orient(KMPLSChannel* p, Vec* a, Vec* b, Vec* c) {
    Vec d1;
    Vec d2;
    f32 len;
    f32 f;

    d1.x = a->x - b->x;
    d1.y = a->y - b->y;
    d1.z = a->z - b->z;
    len = (f32)sqrt(d1.x * d1.x + d1.y * d1.y + d1.z * d1.z);

    d2.x = a->x - c->x;
    d2.y = a->y - c->y;
    d2.z = a->z - c->z;
    if (d2.x * d1.x + d2.y * d1.y + d2.z * d1.z >= 0.0f) {
        return 0.0f;
    }

    f = a->x * d2.x + a->y * d2.y + a->z * d2.z;
    d2.x -= f * a->x;
    d2.y -= f * a->y;
    d2.z -= f * a->z;

    f = (f32)sqrt(d2.x * d2.x + d2.y * d2.y + d2.z * d2.z);
    if (f < 0.001f) {
        return 0.0f;
    }

    f = len * p->dirReviseParam / f;
    a->x -= f * d2.x;
    a->y -= f * d2.y;
    a->z -= f * d2.z;
    return f;
}

static void set_unit_no(KPADChannel chan, s32 unitNo)
{
	// ERRATUM: uses kmpls before test
	KMPLSChannel *kmplsInst = &kmpls->channels[chan];

	if (kmpls == NULL)
		return;

	if (kmplsInst->unitNo != unitNo)
		kmplsInst->highPitchScale = 0.0;

	kmplsInst->unitNo = unitNo;
	kmplsInst->at_0x054 = 1.0
	                    / (360.0 / mpls_assign_deg[kmplsInst->unitNo][0]
	                       * mpls_assign_ct[kmplsInst->unitNo][0]);
	kmplsInst->at_0x058 = 1.0
	                    / (360.0 / mpls_assign_deg[kmplsInst->unitNo][1]
	                       * mpls_assign_ct[kmplsInst->unitNo][1]);
	kmplsInst->at_0x05c = 1.0
	                    / (360.0 / mpls_assign_deg[kmplsInst->unitNo][2]
	                       * mpls_assign_ct[kmplsInst->unitNo][2]);
}

static f32 revise_dir_dir(KPADChannel chan)
{
	// ERRATUM: uses kmpls before test
	KMPLSChannel *kmplsInst = &kmpls->channels[chan];

	if (kmpls == NULL)
		return 0.0f;

	f32 a, b;
	b = move_mpls_orient(kmplsInst, &kmplsInst->mpStatus.dir.X,
	                         &kmplsInst->dir.X, &kmplsInst->dirReviseBase.X);
	a = move_mpls_orient(kmplsInst, &kmplsInst->mpStatus.dir.Y,
	                         &kmplsInst->dir.Y, &kmplsInst->dirReviseBase.Y);

	if (a > b)
		b = a;

	a = move_mpls_orient(kmplsInst, &kmplsInst->mpStatus.dir.Z,
	                         &kmplsInst->dir.Z, &kmplsInst->dirReviseBase.Z);

	if (a > b)
		b = a;

	__KMPLS_normalize_directionXYZ(&kmplsInst->mpStatus.dir, 2.999f);

	return b;
}

f32 revise_dir_acc(s32 chan, KPADMPDir* dir, Vec* acc) {
    KMPLSChannel* p = &kmpls->channels[chan];
    KPADMPDir m;
    KPADMPDir r;
    Vec w;
    Vec v;
    Vec n;
    f32 len;
    f32 f;
    f32 t;

    if (kmpls == NULL) {
        return 0.0f;
    }

    f = acc->x * acc->x + acc->y * acc->y + acc->z * acc->z;
    if (f == 0.0f) {
        return 0.0f;
    }

    len = sqrt(f);
    if (len < 1.0f) {
        /* Using an intermediate variable here causes the decompilation match to fail */
        if (len <= 1.0f - p->accReviseParam.y) {
            return 0.0f;
        }
        f = (1.0f / p->accReviseParam.y) * (len - (1.0f - p->accReviseParam.y));
    } else {
        f = 1.0f + p->accReviseParam.y;
        if (len >= f) {
            return 0.0f;
        }
        f = (-1.0f / p->accReviseParam.y) * (len - f);
    }
    f *= f;
    f *= p->accReviseParam.x;

    t = 1.0f / len;
    n.x = t * acc->x;
    n.y = t * acc->y;
    n.z = t * acc->z;

    w.x = n.x * dir->X.x + n.y * dir->Y.x + n.z * dir->Z.x;
    w.y = n.x * dir->X.y + n.y * dir->Y.y + n.z * dir->Z.y;
    w.z = n.x * dir->X.z + n.y * dir->Y.z + n.z * dir->Z.z;
    v.x = w.x + -w.x * f;
    v.y = w.y + (-1.0f - w.y) * f;
    v.z = w.z + -w.z * f;

    if (__KMPLS_normalize_Fxyz(&v) == 0.0f) {
        return 0.0f;
    }

    __KMPLS_make_vec_dir(&m, &w, &v);
    __KMPLS_mult_dir(&m, dir, &r);
    *dir = r;
    __KMPLS_normalize_directionXYZ(dir, 2.999f);

    w.x -= v.x;
    w.y -= v.y;
    w.z -= v.z;
    return (f32)sqrt(w.x * w.x + w.y * w.y + w.z * w.z);
}

f32 revise_dir_dpd(WPADChannel chan, KPADMPDir *dir, KPADStatus *status)
{
	// ERRATUM: uses kmpls before test
	KMPLSChannel *kmplsInst = &kmpls->channels[chan];

	f32 a = 0.383864f;

	if (kmpls == NULL)
		return 0.0f;

	if (kmpls->channels[chan].aimingModeEnabled != KPADIsEnableAimingMode(chan)
	    || kmpls->channels[chan].sensorHeight != KPADGetSensorHeight(chan))
	{
		kmpls->channels[chan].aimingModeEnabled = KPADIsEnableAimingMode(chan);
		kmpls->channels[chan].sensorHeight = KPADGetSensorHeight(chan);

		dpd_revise_scale(chan);
	}

	a /= kmplsInst->_FC;

	f32 b;
	KPADMPDir dirX, dirY, dirZ;
	Vec vecA, vecB;
	if (status->dpd_valid_fg == 2)
	{
		dirX.X.x = status->horizon.x;
		dirX.X.y = status->horizon.y;
		dirX.X.z = 0.0f;

		dirX.Y.x = -status->horizon.y;
		dirX.Y.y = status->horizon.x;
		dirX.Y.z = 0.0f;

		vecA = vecB = dirX.Z = e_dir.Z;
		vecB.x = -a * status->pos.x;

		__KMPLS_normalize_Fxyz(&vecB);
		__KMPLS_make_vec_dir(&dirZ, &vecA, &vecB);
		__KMPLS_mult_dir(&dirZ, &dirX, &dirY);

		vecA = vecB = dirY.Z;

		b = sqrtf(dir->Z.x * dir->Z.x + dir->Z.z * dir->Z.z);

		vecB.x *= b;
		vecB.z *= b;
		vecB.y = dir->Z.y;

		__KMPLS_make_vec_dir(&dirZ, &vecA, &vecB);
		__KMPLS_mult_dir(&dirZ, &dirY, &dirX);

		dirY = *dir;

		__KMPLS_linear_Direction(dir, &dirX,
		                         kmplsInst->dpdReviseParam, dir);

		dirY.X.x -= dir->X.x;
		dirY.X.y -= dir->X.y;
		dirY.X.z -= dir->X.z;

		dirY.X.x =
			dirY.X.x * dirY.X.x + dirY.X.y * dirY.X.y + dirY.X.z * dirY.X.z;

		dirY.Y.x -= dir->Y.x;
		dirY.Y.y -= dir->Y.y;
		dirY.Y.z -= dir->Y.z;

		dirY.Y.x =
			dirY.Y.x * dirY.Y.x + dirY.Y.y * dirY.Y.y + dirY.Y.z * dirY.Y.z;

		dirY.Z.x -= dir->Z.x;
		dirY.Z.y -= dir->Z.y;
		dirY.Z.z -= dir->Z.z;

		dirY.Z.x =
			dirY.Z.x * dirY.Z.x + dirY.Z.y * dirY.Z.y + dirY.Z.z * dirY.Z.z;

		if (dirY.X.x > dirY.Y.x)
		{
			if (dirY.X.x > dirY.Z.x)
				return sqrtf(dirY.X.x);
			else
				return sqrtf(dirY.Z.x);
		}
		else
		{
			if (dirY.Y.x > dirY.Z.x)
				return sqrtf(dirY.Y.x);
			else
				return sqrtf(dirY.Z.x);
		}
	}

	return 0.0f;
}

void calc_mpls_dir(KMPLSChannel *kmplsInst)
{
	KPADMPDir dir = kmplsInst->mpStatus.dir;
	f32 a, b;

	b = kmplsInst->dirMag * kmplsInst->mpStatus.mpls.x;
	a = kmplsInst->at_0x0b0 * b;
	a = 1.0f + a * a * 0.0001f;
	a *= kmplsInst->at_0x0b4 * b;

	kmplsInst->mpStatus.dir.Y.x += a * dir.Z.x;
	kmplsInst->mpStatus.dir.Y.y += a * dir.Z.y;
	kmplsInst->mpStatus.dir.Y.z += a * dir.Z.z;

	kmplsInst->mpStatus.dir.Z.x -= a * dir.Y.x;
	kmplsInst->mpStatus.dir.Z.y -= a * dir.Y.y;
	kmplsInst->mpStatus.dir.Z.z -= a * dir.Y.z;

	b = kmplsInst->dirMag * kmplsInst->mpStatus.mpls.y;
	a = kmplsInst->at_0x0b0 * b;
	a = 1.0f + a * a * 0.0001f;
	a *= kmplsInst->at_0x0b4 * b;

	kmplsInst->mpStatus.dir.Z.x += a * dir.X.x;
	kmplsInst->mpStatus.dir.Z.y += a * dir.X.y;
	kmplsInst->mpStatus.dir.Z.z += a * dir.X.z;

	kmplsInst->mpStatus.dir.X.x -= a * dir.Z.x;
	kmplsInst->mpStatus.dir.X.y -= a * dir.Z.y;
	kmplsInst->mpStatus.dir.X.z -= a * dir.Z.z;

	b = kmplsInst->dirMag * kmplsInst->mpStatus.mpls.z;
	a = kmplsInst->at_0x0b0 * b;
	a = 1.0f + a * a * 0.0001f;
	a *= kmplsInst->at_0x0b4 * b;

	kmplsInst->mpStatus.dir.X.x += a * dir.Y.x;
	kmplsInst->mpStatus.dir.X.y += a * dir.Y.y;
	kmplsInst->mpStatus.dir.X.z += a * dir.Y.z;

	kmplsInst->mpStatus.dir.Y.x -= a * dir.X.x;
	kmplsInst->mpStatus.dir.Y.y -= a * dir.X.y;
	kmplsInst->mpStatus.dir.Y.z -= a * dir.X.z;

	__KMPLS_normalize_directionXYZ(&kmplsInst->mpStatus.dir, 2.999f);
}

s32 get_mpls_data_x(KMPLSChannel* p, WPADMPStatus* status) {
    f32 zero;
    f64 scale;
    f64 v;
    f64 d;
    f64 r;

    if (status->stat & 0x04) {
        zero = p->mplsCalibLow.pitchZero;
        scale = p->lowPitchScale;
    } else {
        zero = p->mplsCalibHigh.pitchZero;
        scale = p->highPitchScale;
    }

    v = scale * ((f64)status->pitch - zero);
    v -= p->_D80[0];
    d = 50.0 * v;
    if (d < 0.0) {
        d = -d;
    }
    if (d < 0.1) {
        d = 0.1;
    } else if (d > 1.0) {
        d = 1.0;
    }

    p->_D80[0] += v * d;
    r = p->_D80[0] * p->degreeMag.x;
    if (r < 0.0) {
        return (s32)(r - 0.5);
    } else {
        return (s32)(0.5 + r);
    }
}

s32 get_mpls_data_y(KMPLSChannel* p, WPADMPStatus* status) {
    f32 zero;
    f64 scale;
    f64 v;
    f64 d;
    f64 r;

    if (status->stat & 0x08) {
        zero = p->mplsCalibLow.yawZero;
        scale = p->lowYawScale;
    } else {
        zero = p->mplsCalibHigh.yawZero;
        scale = p->highYawScale;
    }

    v = scale * ((f64)status->yaw - zero);
    v -= p->_D80[1];
    d = 50.0 * v;
    if (d < 0.0) {
        d = -d;
    }
    if (d < 0.1) {
        d = 0.1;
    } else if (d > 1.0) {
        d = 1.0;
    }

    p->_D80[1] += v * d;
    r = p->_D80[1] * p->degreeMag.y;
    if (r < 0.0) {
        return (s32)(r - 0.5);
    } else {
        return (s32)(0.5 + r);
    }
}

s32 get_mpls_data_z(KMPLSChannel* p, WPADMPStatus* status) {
    f32 zero;
    f64 scale;
    f64 v;
    f64 d;
    f64 r;

    if (status->stat & 0x02) {
        zero = p->mplsCalibLow.rollZero;
        scale = p->lowRollScale;
    } else {
        zero = p->mplsCalibHigh.rollZero;
        scale = p->highRollScale;
    }

    v = scale * ((f64)status->roll - zero);
    v -= p->_D80[2];
    d = 50.0 * v;
    if (d < 0.0) {
        d = -d;
    }
    if (d < 0.1) {
        d = 0.1;
    } else if (d > 1.0) {
        d = 1.0;
    }

    p->_D80[2] += v * d;
    r = p->_D80[2] * p->degreeMag.z;
    if (r < 0.0) {
        return (s32)(r - 0.5);
    } else {
        return (s32)(0.5 + r);
    }
}

void read_mpls(WPADChannel chan, s32 offset, s32 count)
{
	// ERRATUM: uses kmpls before test
	KMPLSChannel *kmplsInst = &kmpls->channels[chan];

	if (count <= 0)
		return;

	if (kmpls == NULL)
		return;

	KPADMPStatus mpStatus;
	Vec vec;
	KPADUnifiedWpadStatus *uwStatus;

	// I definitely know what all of these are
	s32 stack_0x64;
	s32 stack_0x60;
	s32 stack_0x5c;
	s32 stack_0x58;
	s32 stack_0x54;
	s32 stack_0x50;
	s32 stack_0x4c;
	s32 stack_0x48;
	s32 stack_0x44;
	s32 stack_0x40;
	s32 stack_0x3c;
	s32 stack_0x38;
	s32 stack_0x34;
	s32 stack_0x30;
	s32 stack_0x2c;
	s32 stack_0x28;
	s32 stack_0x24;
	s32 stack_0x20;

	// zeroDrift
	f32 zdP1;
	s32 zdP2;
	f32 zdP3;

	s32 index;

	u8 zeroDriftEnabled;

	f32 a;

	if (kmplsInst->calibrating)
	{
		zeroDriftEnabled = TRUE;

		zdP1 = kmplsInst->at_0x0c4;
		zdP2 = 1500.0f * kmplsInst->at_0x0c4;
		zdP3 = 0.9f;
	}
	else
	{
		zeroDriftEnabled = kmpls->channels[chan].zeroDriftEnabled;

		zdP1 = kmpls->channels[chan].zeroDriftParam1;
		zdP2 = kmpls->channels[chan].zeroDriftParam2;
		zdP3 = kmpls->channels[chan].zeroDriftParam3;
	}

	stack_0x40 = -(stack_0x3c = mpls_assign_ct[kmplsInst->unitNo][0]);
	stack_0x38 = -(stack_0x34 = mpls_assign_ct[kmplsInst->unitNo][1]);
	stack_0x30 = -(stack_0x2c = mpls_assign_ct[kmplsInst->unitNo][2]);

	stack_0x28 = __KMPLS_f2i(zdP1 / kmplsInst->at_0x054);
	stack_0x24 = __KMPLS_f2i(zdP1 / kmplsInst->at_0x058);
	stack_0x20 = __KMPLS_f2i(zdP1 / kmplsInst->at_0x05c);

	if (stack_0x28 == 0)
		++stack_0x28;

	if (stack_0x24 == 0)
		++stack_0x24;

	if (stack_0x20 == 0)
		++stack_0x20;

	kmplsInst->dampenXCount = kmplsInst->dampenYCount = kmplsInst->dampenZCount = 0;

	kmplsInst->at_0x0e8 = 1.0f;
	kmplsInst->at_0x0ec = 1.0f;

	do
	{
		index = offset - count - 1;

		if (index < 0)
			index += kmplsInst->ringBufExLen + 16;

		if (index >= 16)
			uwStatus = kmplsInst->ringBufEx + (index - 16);
		else
			uwStatus = kmplsInst->ringBuf + index;

		vec = kmplsInst->at_0x03c;
		kmplsInst->at_0x03c = kmplsInst->mpStatus.mpls;

		if (uwStatus->u.core.err != WPAD_ESUCCESS)
		{
			kmplsInst->mpStatus.mpls.x += kmplsInst->at_0x048.x *=
				kmpls->dampLimit;
			kmplsInst->mpStatus.mpls.y += kmplsInst->at_0x048.y *=
				kmpls->dampLimit;
			kmplsInst->mpStatus.mpls.z += kmplsInst->at_0x048.z *=
				kmpls->dampLimit;

			kmplsInst->at_0x0e8 = 0.0f;
			kmplsInst->at_0x0ec = 0.0f;
		}
		else
		{
			// % ARRAY_LENGTH(*kmplsInst->at_0x180)
			kmplsInst->at_0x17c = kmplsInst->at_0x17c + 1 & 0xff;

			// x

			if (kmplsInst->unitNo < 2)
				stack_0x44 = get_mpls_data_x(kmplsInst, &uwStatus->u.mp);
			else
				stack_0x44 = uwStatus->u.mp.ext.fs.fsAccZ;

			kmplsInst->at_0x180[kmplsInst->at_0x17c] = stack_0x44;
			stack_0x5c = 1;
			stack_0x64 = stack_0x44 - __KMPLS_f2i(kmplsInst->fxyz.x);

			if (stack_0x64 <= stack_0x40 || stack_0x64 >= stack_0x3c)
			{
				kmplsInst->mpStatus.mpls.x += kmplsInst->at_0x048.x *=
					kmpls->dampLimit;

				++kmplsInst->dampenXCount;
				kmplsInst->at_0x0e8 = 0.0f;
			}
			else
			{
				kmplsInst->mpStatus.mpls.x = stack_0x44;
				stack_0x48 = stack_0x44;
				stack_0x64 = stack_0x44 - stack_0x28;
				stack_0x60 = stack_0x44 + stack_0x28;

				// % ARRAY_LENGTH(*kmplsInst->at_0x180)
				stack_0x50 = (kmplsInst->at_0x17c - 1) & 0xff;
				stack_0x4c = (kmplsInst->at_0x17c - zdP2) & 0xff;

				do
				{
					if (kmplsInst->at_0x180[stack_0x50] < stack_0x64)
						break;

					if (kmplsInst->at_0x180[stack_0x50] > stack_0x60)
						break;

					stack_0x48 += kmplsInst->at_0x180[stack_0x50];
					++stack_0x5c;
					stack_0x50 = stack_0x50 - 1 & 0xff;
				} while (stack_0x50 != stack_0x4c);

				a = (f32)(stack_0x5c - 1) / (f32)(zdP2 - 1);

				a *= a;
				a *= a;
				a *= a;
				a *= a;
				a *= a;

				kmplsInst->mpStatus.mpls.x += a
				                            * ((f32)stack_0x48 / (f32)stack_0x5c
				                               - kmplsInst->mpStatus.mpls.x);

				if (zeroDriftEnabled)
				{
					a *= zdP3;
					kmplsInst->fxyz.x +=
						a * (kmplsInst->mpStatus.mpls.x - kmplsInst->fxyz.x);
				}

				kmplsInst->mpStatus.mpls.x =
					kmplsInst->at_0x054
					* (kmplsInst->mpStatus.mpls.x - kmplsInst->fxyz.x);

				if (kmplsInst->zeroPlayEnabled)
				{
					if (kmplsInst->mpStatus.mpls.x >= -kmplsInst->zeroPlayParam
					    && kmplsInst->mpStatus.mpls.x
					           <= kmplsInst->zeroPlayParam)
					{
						if (kmplsInst->mpStatus.mpls.x < 0.0)
							a = -kmplsInst->mpStatus.mpls.x;
						else
							a = kmplsInst->mpStatus.mpls.x;

						a = 1.0f - a / kmplsInst->zeroPlayParam;

						if (a < kmplsInst->at_0x0e8)
							kmplsInst->at_0x0e8 = a;

						kmplsInst->mpStatus.mpls.x = 0.0f;
					}
					else
					{
						kmplsInst->at_0x0e8 = 0.0f;
					}
				}

				if (kmplsInst->unitNo == 1)
				{
					kmplsInst->at_0x048.x =
						(kmplsInst->mpStatus.mpls.x - vec.x) * 0.5f;
				}
				else
				{
					kmplsInst->at_0x048.x =
						kmplsInst->mpStatus.mpls.x - kmplsInst->at_0x03c.x;
				}
			}

			// y

			if (kmplsInst->unitNo < 2)
				stack_0x44 = get_mpls_data_y(kmplsInst, &uwStatus->u.mp);
			else
				stack_0x44 = -uwStatus->u.mp.ext.fs.fsAccX;

			kmplsInst->at_0x580[kmplsInst->at_0x17c] = stack_0x44;
			stack_0x58 = 1;
			stack_0x64 = stack_0x44 - __KMPLS_f2i(kmplsInst->fxyz.y);

			if (stack_0x64 <= stack_0x38 || stack_0x64 >= stack_0x34)
			{
				kmplsInst->mpStatus.mpls.y += kmplsInst->at_0x048.y *=
					kmpls->dampLimit;
				++kmplsInst->dampenYCount;
				kmplsInst->at_0x0e8 = 0.0f;
			}
			else
			{
				kmplsInst->mpStatus.mpls.y = stack_0x44;
				stack_0x48 = stack_0x44;
				stack_0x64 = stack_0x44 - stack_0x24;
				stack_0x60 = stack_0x44 + stack_0x24;
				stack_0x50 = (kmplsInst->at_0x17c - 1) & 0xff;
				stack_0x4c = (kmplsInst->at_0x17c - zdP2) & 0xff;

				do
				{
					if (kmplsInst->at_0x580[stack_0x50] < stack_0x64)
						break;

					if (kmplsInst->at_0x580[stack_0x50] > stack_0x60)
						break;

					stack_0x48 += kmplsInst->at_0x580[stack_0x50];
					++stack_0x58;
					stack_0x50 = (u8)(stack_0x50 - 1);
				} while (stack_0x50 != stack_0x4c);

				a = (f32)(stack_0x58 - 1) / (f32)(zdP2 - 1);

				a *= a;
				a *= a;
				a *= a;
				a *= a;
				a *= a;

				kmplsInst->mpStatus.mpls.y += a
				                            * ((f32)stack_0x48 / (f32)stack_0x58
				                               - kmplsInst->mpStatus.mpls.y);

				if (zeroDriftEnabled)
				{
					a *= zdP3;
					kmplsInst->fxyz.y +=
						a
						* (kmplsInst->mpStatus.mpls.y - kmplsInst->fxyz.y);
				}

				kmplsInst->mpStatus.mpls.y =
					kmplsInst->at_0x058
					* (kmplsInst->mpStatus.mpls.y - kmplsInst->fxyz.y);

				if (kmplsInst->zeroPlayEnabled)
				{
					if (kmplsInst->mpStatus.mpls.y >= -kmplsInst->zeroPlayParam
					    && kmplsInst->mpStatus.mpls.y
					           <= kmplsInst->zeroPlayParam)
					{
						if (kmplsInst->mpStatus.mpls.y < 0.0)
							a = -kmplsInst->mpStatus.mpls.y;
						else
							a = kmplsInst->mpStatus.mpls.y;

						a = 1.0f - a / kmplsInst->zeroPlayParam;

						if (a < kmplsInst->at_0x0e8)
							kmplsInst->at_0x0e8 = a;

						kmplsInst->mpStatus.mpls.y = 0.0f;
					}
					else
					{
						kmplsInst->at_0x0e8 = 0.0f;
					}
				}

				if (kmplsInst->unitNo == 1)
				{
					kmplsInst->at_0x048.y =
						(kmplsInst->mpStatus.mpls.y - vec.y) * 0.5f;
				}
				else
				{
					kmplsInst->at_0x048.y =
						kmplsInst->mpStatus.mpls.y - kmplsInst->at_0x03c.y;
				}
			}

			// z

			if (kmplsInst->unitNo < 2)
				stack_0x44 = get_mpls_data_z(kmplsInst, &uwStatus->u.mp);
			else
				stack_0x44 = uwStatus->u.mp.ext.fs.fsAccY;

			kmplsInst->at_0x980[kmplsInst->at_0x17c] = stack_0x44;
			stack_0x54 = 1;
			stack_0x64 = stack_0x44 - __KMPLS_f2i(kmplsInst->fxyz.z);

			if (stack_0x64 <= stack_0x30 || stack_0x64 >= stack_0x2c)
			{
				kmplsInst->mpStatus.mpls.z += kmplsInst->at_0x048.z *=
					kmpls->dampLimit;
				++kmplsInst->dampenZCount;
				kmplsInst->at_0x0e8 = 0.0f;
			}
			else
			{
				kmplsInst->mpStatus.mpls.z = stack_0x44;
				stack_0x48 = stack_0x44;
				stack_0x64 = stack_0x44 - stack_0x20;
				stack_0x60 = stack_0x44 + stack_0x20;
				stack_0x50 = (kmplsInst->at_0x17c - 1) & 0xff;
				stack_0x4c = (kmplsInst->at_0x17c - zdP2) & 0xff;

				do
				{
					if (kmplsInst->at_0x980[stack_0x50] < stack_0x64)
						break;

					if (kmplsInst->at_0x980[stack_0x50] > stack_0x60)
						break;

					stack_0x48 += kmplsInst->at_0x980[stack_0x50];
					++stack_0x54;
					stack_0x50 = (u8)(stack_0x50 - 1);
				} while (stack_0x50 != stack_0x4c);

				a = (f32)(stack_0x54 - 1) / (f32)(zdP2 - 1);

				a *= a;
				a *= a;
				a *= a;
				a *= a;
				a *= a;

				kmplsInst->mpStatus.mpls.z += a
				                            * ((f32)stack_0x48 / (f32)stack_0x54
				                               - kmplsInst->mpStatus.mpls.z);

				if (zeroDriftEnabled)
				{
					a *= zdP3;
					kmplsInst->fxyz.z +=
						a
						* (kmplsInst->mpStatus.mpls.z - kmplsInst->fxyz.z);
				}

				kmplsInst->mpStatus.mpls.z =
					kmplsInst->at_0x05c
					* (kmplsInst->mpStatus.mpls.z - kmplsInst->fxyz.z);

				if (kmplsInst->zeroPlayEnabled)
				{
					if (kmplsInst->mpStatus.mpls.z >= -kmplsInst->zeroPlayParam
					    && kmplsInst->mpStatus.mpls.z
					           <= kmplsInst->zeroPlayParam)
					{
						if (kmplsInst->mpStatus.mpls.z < 0.0)
							a = -kmplsInst->mpStatus.mpls.z;
						else
							a = kmplsInst->mpStatus.mpls.z;

						a = 1.0f - a / kmplsInst->zeroPlayParam;

						if (a < kmplsInst->at_0x0e8)
							kmplsInst->at_0x0e8 = a;

						kmplsInst->mpStatus.mpls.z = 0.0f;
					}
					else
					{
						kmplsInst->at_0x0e8 = 0.0f;
					}
				}

				if (kmplsInst->unitNo == 1)
				{
					kmplsInst->at_0x048.z =
						(kmplsInst->mpStatus.mpls.z - vec.z) * 0.5f;
				}
				else
				{
					kmplsInst->at_0x048.z =
						kmplsInst->mpStatus.mpls.z - kmplsInst->at_0x03c.z;
				}
			}

			if (stack_0x5c < stack_0x58)
			{
				if (stack_0x5c < stack_0x54)
					stack_0x54 = stack_0x5c;
			}
			else
			{
				if (stack_0x58 < stack_0x54)
					stack_0x54 = stack_0x58;
			}

			a = (f32)(stack_0x54 - 1) / (f32)(zdP2 - 1);

			if (a < kmplsInst->at_0x0ec)
				kmplsInst->at_0x0ec = a;
		}

		kmplsInst->mpStatus.angle.x +=
			kmplsInst->at_0x0ac * kmplsInst->mpStatus.mpls.x;
		kmplsInst->mpStatus.angle.y +=
			kmplsInst->at_0x0ac * kmplsInst->mpStatus.mpls.y;
		kmplsInst->mpStatus.angle.z +=
			kmplsInst->at_0x0ac * kmplsInst->mpStatus.mpls.z;

		calc_mpls_dir(kmplsInst);

		if (kmpls->samplingCb != NULL)
		{
			// not full copy?
			mpStatus.mpls = kmplsInst->mpStatus.mpls;
			mpStatus.angle = kmplsInst->mpStatus.angle;
			mpStatus.dir = kmplsInst->mpStatus.dir;

			(*kmpls->samplingCb)(chan, &mpStatus);
		}
	} while (--count);

	kmpls->samplingCb = NULL;
}

void set_calibration_data(s32 chan) {
    KMPLSChannel* p = &kmpls->channels[chan];
    f64 d;

    if (kmpls == NULL) {
        return;
    }

    if (p->unitNo >= 2) {
        p->highPitchScale = 0.0;
        return;
    }

    WPADiGetMplsCalibration(chan, &p->mplsCalibHigh, &p->mplsCalibLow);
    if (p->mplsCalibHigh.pitchScale == 0.0f || p->mplsCalibHigh.yawScale == 0.0f || p->mplsCalibHigh.rollScale == 0.0f ||
        p->mplsCalibLow.pitchScale == 0.0f || p->mplsCalibLow.yawScale == 0.0f || p->mplsCalibLow.rollScale == 0.0f) {
        p->highPitchScale = 0.0;
        return;
    }

    d = 5242.879375 * p->mplsCalibHigh.degrees;
    p->highPitchScale = d / p->mplsCalibHigh.pitchScale;
    p->highYawScale = d / p->mplsCalibHigh.yawScale;
    p->highRollScale = d / p->mplsCalibHigh.rollScale;

    d = 5242.879375 * p->mplsCalibLow.degrees;
    p->lowPitchScale = d / p->mplsCalibLow.pitchScale;
    p->lowYawScale = d / p->mplsCalibLow.yawScale;
    p->lowRollScale = d / p->mplsCalibLow.rollScale;

    p->wpadCBStatus = 1;
    KMPLSStartCalibration(chan);
}

void KMPLSSetKpadRingBuffer(s32 chan, KPADUnifiedWpadStatus* ringBuf, KPADUnifiedWpadStatus* ringBufEx, u32 ringBufExLen) {
    KMPLSChannel* p = &kmpls->channels[chan];

    if (kmpls == NULL) {
        return;
    }

    p->ringBuf = ringBuf;
    p->ringBufEx = ringBufEx;
    p->ringBufExLen = ringBufExLen;
}

void KMPLSRead(KPADChannel chan, KPADMPStatus *mpStatus, s32 offset,
               s32 count, KPADStatus *kpad_p, f64 dt)
{
	// ERRATUM: uses kmpls before test, uses chan before assertion
	KMPLSChannel *kmplsInst = &kmpls->channels[chan];

	// ERRATUM: uses kpad_p before assertion
	KPADStatus *kp = kpad_p;

	WPADDeviceType devType;
	WPADMplsCommand mplsCmd;

	OSAssert_Line(1684, (chan >= 0) && (chan < WPAD_MAX_CONTROLLERS));
	OSAssert_Line(1685, kpad_p != NULL);

	if (kmpls == NULL)
		return;

	s32 unitNo = 2;

	if (WPADProbe(chan, &devType) != WPAD_ENODEV
	    && (devType == WPAD_DEV_MOTION_PLUS
	        || devType == WPAD_DEV_MPLS_PT_FS
	        || devType == WPAD_DEV_MPLS_PT_CLASSIC
	        || devType == WPAD_DEV_MPLS_PT_FUTURE))
	{
		mplsCmd = WPADiGetMplsStatus(chan);

		if (mplsCmd == WPAD_DEV_MODE_MPLS_PT_MAIN)
		{
			unitNo = 0;
		}
		else if (mplsCmd != WPAD_DEV_MODE_NORMAL)
		{
			if (devType == WPAD_DEV_MOTION_PLUS)
				unitNo = 0;
			else
				unitNo = 1;

			kmplsInst->unitNo = unitNo;
		}
	}

	set_unit_no(chan, unitNo);

	// unitNo always != 2
	if (count > 0 && kpad_p != NULL && unitNo != 2)
	{
		kmplsInst->at_0x0ac = dt;
		kmplsInst->at_0x0b0 = 360.0 * dt;
		kmplsInst->at_0x0b4 = M_TAU * dt;

		if (kmplsInst->highPitchScale == 0.0)
			set_calibration_data(chan);

		kmplsInst->dir = kmplsInst->mpStatus.dir;

		read_mpls(chan, offset, count);

		if (kmplsInst->calibrating)
			work_calibration(chan);

		if (kmplsInst->dirReviseEnabled)
			kmplsInst->dirRevised = revise_dir_dir(chan);
		else
			kmplsInst->dirRevised = 0.0f;

		if (kmplsInst->accReviseEnabled)
		{
			kmplsInst->accRevised =
				revise_dir_acc(chan, &kmplsInst->mpStatus.dir, &kp->acc);
		}
		else
		{
			kmplsInst->accRevised = 0.0f;
		}

		if (kmplsInst->dpdReviseEnabled)
		{
			kmplsInst->dpdRevised =
				revise_dir_dpd(chan, &kmplsInst->mpStatus.dir, kp);
		}
		else
		{
			kmplsInst->dpdRevised = 0.0f;
		}
	}

	// not full copy?
	mpStatus->mpls	= kmplsInst->mpStatus.mpls;
	mpStatus->angle	= kmplsInst->mpStatus.angle;
	mpStatus->dir	= kmplsInst->mpStatus.dir;
}

void KMPLSSetSamplingCallback(KPADMplsSamplingCallback callback) {
    if (kmpls == NULL) {
        return;
    }

    kmpls->samplingCb = callback;
}

void KMPLSStartCalibration(s32 chan) {
    KMPLSChannel* p = &kmpls->channels[chan];

    if (kmpls == NULL) {
        return;
    }

    p->calibrating = 1;
    p->at_0x0c4 = 0.03f;
    reset_calibration(chan);
}
