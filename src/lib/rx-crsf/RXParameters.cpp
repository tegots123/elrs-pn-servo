#include "targets.h"
#if !defined(UNIT_TEST)
#include "RXEndpoint.h"
#include "FHSS.h"
#include "POWERMGNT.h"
#include "config.h"
#include "deferred.h"
#include "devServoOutput.h"
#include "devHwEsc.h"
#include "HwEscProtocol.h"
#include "devPnServo.h"
#include "PnServoProtocol.h"
#include "helpers.h"
#include "rxtx_intf.h"
#include "logging.h"

#define RX_HAS_SERIAL1 (GPIO_PIN_SERIAL1_TX != UNDEF_PIN || OPT_HAS_SERVO_OUTPUT)

extern void reconfigureSerial();
#if defined(PLATFORM_ESP32)
extern void reconfigureSerial1();
#endif
extern bool BindingModeRequest;

extern RXEndpoint crsfReceiver;

#if defined(Regulatory_Domain_EU_CE_2400)
#if defined(RADIO_LR1121) || defined(RADIO_LR2021)
char strPowerLevels[] = "10/10;25/25;25/50;25/100;25/250;25/500;25/1000;25/2000;MatchTX ";
#else
char strPowerLevels[] = "10;25;50;100;250;500;1000;2000;MatchTX ";
#endif
#else
char strPowerLevels[] = "10;25;50;100;250;500;1000;2000;MatchTX ";
#endif
static char modelString[] = "000";
static char pwmModes[] = "50Hz;60Hz;100Hz;160Hz;333Hz;400Hz;10kHzDuty;On/Off;DShot;DShot 3D;Serial RX;Serial TX;I2C SCL;I2C SDA;Serial2 RX;Serial2 TX";

static selectionParameter luaSerialProtocol = {
    {"Protocol", CRSF_TEXT_SELECTION},
    0, // value
  "CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;MAVLink;DisplayPort;GPS;Scorpion",
    STR_EMPTYSPACE
};

#if defined(PLATFORM_ESP32)
static selectionParameter luaSerial1Protocol = {
    {"Protocol2", CRSF_TEXT_SELECTION},
    0, // value
  "Off;CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;Tramp;SmartAudio;DisplayPort;GPS;Scorpion",
    STR_EMPTYSPACE
};
#endif

static selectionParameter luaSBUSFailsafeMode = {
    {"SBUS failsafe", CRSF_TEXT_SELECTION},
    0, // value
    "No Pulses;Last Pos",
    STR_EMPTYSPACE
};

static int8Parameter luaTargetSysId = {
  {"Target SysID", CRSF_UINT8},
  {
    {
      (uint8_t)1,       // value - default to 1
      (uint8_t)1,       // min
      (uint8_t)255,     // max
    }
  },
  STR_EMPTYSPACE
};
static int8Parameter luaSourceSysId = {
  {"Source SysID", CRSF_UINT8},
  {
    {
      (uint8_t)255,       // value - default to 255
      (uint8_t)1,         // min
      (uint8_t)255,       // max
    }
  },
  STR_EMPTYSPACE
};

static selectionParameter luaTlmPower = {
    {"Tlm Power", CRSF_TEXT_SELECTION},
    0, // value
    strPowerLevels,
    "mW"
};

static selectionParameter luaAntennaMode = {
    {"Antenna Mode", CRSF_TEXT_SELECTION},
    0, // value
    "Antenna 1;Antenna 2;Diversity",
    STR_EMPTYSPACE
};

static selectionParameter luaAntennaGroup = {
    {"Ant. Group", CRSF_TEXT_SELECTION},
    0, // value
    "External;Builtin",
    STR_EMPTYSPACE
};

static folderParameter luaTeamraceFolder = {
    {"Team Race", CRSF_FOLDER},
};

static selectionParameter luaTeamraceChannel = {
    {"Channel", CRSF_TEXT_SELECTION},
    0, // value
    "AUX2;AUX3;AUX4;AUX5;AUX6;AUX7;AUX8;AUX9;AUX10;AUX11;AUX12",
    STR_EMPTYSPACE
};

static selectionParameter luaTeamracePosition = {
    {"Position", CRSF_TEXT_SELECTION},
    0, // value
    "Disabled;1/Low;2;3;Mid;4;5;6/High",
    STR_EMPTYSPACE
};

//----------------------------Info-----------------------------------

static stringParameter luaModelNumber = {
    {"Model Id", CRSF_INFO},
    modelString
};

static stringParameter luaELRSversion = {
    {version_domain, CRSF_INFO},
    commit
};

//----------------------------Info-----------------------------------

//---------------------------- WiFi -----------------------------


//---------------------------- WiFi -----------------------------

//---------------------------- Output Mapping -----------------------------

static folderParameter luaMappingFolder = {
    {"Output Mapping", CRSF_FOLDER},
};

static int8Parameter luaMappingChannelOut = {
  {"Output Ch", CRSF_UINT8},
  {
    {
      (uint8_t)5,       // value - start on AUX1, value is 1-16, not zero-based
      1,                // min
      PWM_MAX_CHANNELS, // max
    }
  },
  STR_EMPTYSPACE
};

static int8Parameter luaMappingChannelIn = {
  {"Input Ch", CRSF_UINT8},
  {
    {
      0,                 // value
      1,                 // min
      CRSF_NUM_CHANNELS, // max
    }
  },
  STR_EMPTYSPACE
};

static selectionParameter luaMappingOutputMode = {
    {"Output Mode", CRSF_TEXT_SELECTION},
    0, // value
    pwmModes,
    STR_EMPTYSPACE
};

static selectionParameter luaMappingInverted = {
    {"Invert", CRSF_TEXT_SELECTION},
    0, // value
    "Off;On",
    STR_EMPTYSPACE
};

static selectionParameter luaMappingStretch = {
    {"Stretch", CRSF_TEXT_SELECTION},
    0, // value
    "Off;On",
    STR_EMPTYSPACE
};

// Futaba SR (Super Response) servos: 833 Hz, half-width pulses. Uses the 'narrow' config bit.
static selectionParameter luaMappingFutabaSR = {
    {"Futaba SR", CRSF_TEXT_SELECTION},
    0, // value
    "Off;On",
    STR_EMPTYSPACE
};

// Option order follows eServoOutputFailsafeMode, which differs from eFailsafeMode
static selectionParameter luaMappingFailsafeMode = {
    {"Failsafe", CRSF_TEXT_SELECTION},
    0, // value
    "Set Pos;No Pulses;Last Pos",
    STR_EMPTYSPACE
};

// int16Parameter properties go to the wire as stored, so they are kept big-endian
static int16Parameter luaMappingFailsafePos = {
  {"Failsafe Pos", CRSF_UINT16},
  {
    {
      0,                             // value
      htobe16(US_CHANNEL_VALUE_MIN), // min
      htobe16(US_CHANNEL_VALUE_MAX), // max
    }
  },
  "us"
};

static commandParameter luaSetFailsafe = {
    {"Set Failsafe Pos", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

//---------------------------- Output Mapping -----------------------------

static selectionParameter luaBindStorage = {
    {"Bind Storage", CRSF_TEXT_SELECTION},
    0, // value
    "Persistent;Volatile;Returnable;Administered",
    STR_EMPTYSPACE
};

static commandParameter luaBindMode = {
    {STR_EMPTYSPACE, CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};


//---------------------------- Hobbywing ESC -----------------------------

static folderParameter luaHwEscFolder = {
    {"Hobbywing ESC", CRSF_FOLDER},
};

static char hwEscOutputs[4 + PWM_MAX_CHANNELS * 3] = "Off";

static selectionParameter luaHwEscOutput = {
    {"ESC Output", CRSF_TEXT_SELECTION},
    0, // value
    hwEscOutputs,
    STR_EMPTYSPACE
};

static commandParameter luaHwEscProg = {
    {"Program ESC", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static stringParameter luaHwEscLastReset = {
    {"Reset", (crsf_value_type_e)(CRSF_INFO | CRSF_FIELD_HIDDEN)},
    STR_EMPTYSPACE
};

static commandParameter luaHwEscRead = {
    {"Read ESC", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaHwEscDefaults = {
    {"Load Defaults", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaHwEscSaveBackup = {
    {"Save Backup", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaHwEscLoadBackup = {
    {"Load Backup", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaHwEscWrite = {
    {"Write to ESC", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

#define HWESC_SEL(var, name, opts, units) \
    static selectionParameter var = {{name, CRSF_TEXT_SELECTION}, 0, opts, units};
#define HWESC_NUM(var, name, mn, mx, units) \
    static int8Parameter var = {{name, CRSF_UINT8}, {{(uint8_t)(mn), (uint8_t)(mn), (uint8_t)(mx)}}, units};

HWESC_SEL(luaHwRunMode, "Running Mode", "Fwd/Br;Fwd/Rev/Br;Fwd/Rev", STR_EMPTYSPACE)
HWESC_SEL(luaHwMaxFwd, "Max Forward", "30;32;34;36;38;40;42;44;46;48;50;53;56;59;62;65;68;71;74;77;80;85;90;95;100", "%")
HWESC_SEL(luaHwMaxRev, "Max Reverse", "25;50;75;100", "%")
HWESC_SEL(luaHwCutoff, "Cutoff", "Off;Auto;4.0;4.1;4.2;4.3;4.4;4.5;4.6;4.7;4.8;4.9;5.0;5.1;5.2;5.3;5.4;5.5;5.6;5.7;5.8;5.9;6.0;6.1;6.2;6.3;6.4;6.5;6.6;6.7;6.8;6.9;7.0;7.1;7.2;7.3;7.4", "V")
HWESC_SEL(luaHwThermal, "Thermal Prot", "Off;105C;125C", STR_EMPTYSPACE)
HWESC_SEL(luaHwBec, "BEC Voltage", "6.0V;7.4V", STR_EMPTYSPACE)
HWESC_SEL(luaHwRotation, "Motor Rotation", "CCW;CW", STR_EMPTYSPACE)
HWESC_NUM(luaHwThrRate, "Throttle Rate", 1, 30, STR_EMPTYSPACE)
HWESC_NUM(luaHwNeutral, "Neutral Range", 3, 10, "%")
HWESC_NUM(luaHwInitForce, "Initial Force", 1, 15, "%")
HWESC_NUM(luaHwCoast, "Coast", 0, 15, "%")
HWESC_SEL(luaHwPwm, "Drive Freq", "1K;2K;4K;8K;12K;16K;24K;32K;Custom", "Hz")
HWESC_NUM(luaHwSoftVal, "Soften Value", 0, 30, "deg")
HWESC_SEL(luaHwSoftRange, "Soften Range", "0;10;20;25;30;35;40;45;50;55;60;65;70;75", "%")
HWESC_NUM(luaHwDragBrake, "Drag Brake", 0, 100, "%")
HWESC_NUM(luaHwMaxBrake, "Max Brake", 0, 100, "%")
HWESC_NUM(luaHwBrakeRate, "Brake Rate", 1, 20, STR_EMPTYSPACE)
HWESC_SEL(luaHwBrakeFreq, "Brake Freq", "1K;2K;3K;4K;6K;8K;12K;16K;Custom", "Hz")
HWESC_NUM(luaHwBoost, "Boost Timing", 0, 56, "deg")
HWESC_SEL(luaHwBoostAct, "Boost Activ.", "RPM;Auto", STR_EMPTYSPACE)
HWESC_NUM(luaHwBoostStart, "Boost Start", 1, 70, "x500rpm")
HWESC_NUM(luaHwBoostEnd, "Boost End", 6, 120, "x500rpm")
HWESC_NUM(luaHwTurbo, "Turbo Timing", 0, 56, "deg")
HWESC_SEL(luaHwTurboDelay, "Turbo Delay", "Instant;0.02;0.05;0.1;0.15;0.2;0.25;0.3;0.4;0.5;0.7;1.0", "s")
HWESC_SEL(luaHwTurboUp, "Turbo Ramp Up", "3;6;9;12;15;18;21;24;27;30;Instant", "deg/.1s")
HWESC_SEL(luaHwTurboDown, "Turbo Ramp Dn", "3;6;9;12;15;18;21;24;27;30;Instant", "deg/.1s")

struct HwEscLuaField
{
    propertiesCommon *param;
    bool selection;
    int8_t shift; // shown = raw + shift (numbers only)
};

// Same order as HwEsc::Setting
static const HwEscLuaField hwEscFields[HwEsc::S_COUNT] = {
    {&luaHwRunMode.common, true, 0},
    {&luaHwMaxFwd.common, true, 0},
    {&luaHwMaxRev.common, true, 0},
    {&luaHwCutoff.common, true, 0},
    {&luaHwThermal.common, true, 0},
    {&luaHwBec.common, true, 0},
    {&luaHwRotation.common, true, 0},
    {&luaHwThrRate.common, false, 0},
    {&luaHwNeutral.common, false, 3},
    {&luaHwInitForce.common, false, 1},
    {&luaHwCoast.common, false, 0},
    {&luaHwPwm.common, true, 0},
    {&luaHwSoftVal.common, false, 0},
    {&luaHwSoftRange.common, true, 0},
    {&luaHwDragBrake.common, false, 0},
    {&luaHwMaxBrake.common, false, 0},
    {&luaHwBrakeRate.common, false, 0},
    {&luaHwBrakeFreq.common, true, 0},
    {&luaHwBoost.common, false, 0},
    {&luaHwBoostAct.common, true, 0},
    {&luaHwBoostStart.common, false, 1},
    {&luaHwBoostEnd.common, false, 6},
    {&luaHwTurbo.common, false, 0},
    {&luaHwTurboDelay.common, true, 0},
    {&luaHwTurboUp.common, true, 0},
    {&luaHwTurboDown.common, true, 0},
};

// Hidden field read by the "HW ESC" tool script, so it gets everything in one request:
// [state+'0'] [valid '0'/'1'] [dirty '0'/'1'] [output+'0'] [prog mode '0'/'1'] [backup '0'/'1'] then raw+1 for each of the 26
// settings (never 0), then the status message
static char hwEscRawValue[6 + HwEsc::S_COUNT + 32];
static stringParameter luaHwEscRaw = {
    {"ESC Raw", (crsf_value_type_e)(CRSF_INFO | CRSF_FIELD_HIDDEN)},
    hwEscRawValue
};

static void hwEscBuildRaw()
{
    char *p = hwEscRawValue;
    const int8_t out = hwEscGetOutput();
    *p++ = '0' + hwEscGetState();
    *p++ = hwEscBlockValid() ? '1' : '0';
    *p++ = hwEscIsDirty() ? '1' : '0';
    *p++ = '0' + (out < 0 ? 0 : out + 1);
    *p++ = hwEscInProgMode() ? '1' : '0';
    *p++ = hwEscHasBackup() ? '1' : '0';
    for (uint8_t i = 0; i < HwEsc::S_COUNT; i++)
        *p++ = (char)(hwEscGetRaw(i) + 1);
    strncpy(p, hwEscGetMessage(), sizeof(hwEscRawValue) - (p - hwEscRawValue) - 1);
    hwEscRawValue[sizeof(hwEscRawValue) - 1] = '\0';
}

static uint32_t hwEscResultAt; // when the last result started being shown

static void luaparamHwEscOutput(propertiesCommon *item, uint8_t arg)
{
    UNUSED(item);
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        rx_config_pwm_t pwm;
        pwm.raw = config.GetPwmChannel(ch)->raw;
        const bool want = (arg != 0) && (ch == arg - 1);
        if (pwm.val.hwEsc != want)
        {
            pwm.val.hwEsc = want;
            config.SetPwmChannelRaw(ch, pwm.raw);
        }
    }
}

static void hwEscLoadFields()
{
    const int8_t out = hwEscGetOutput();
    luaHwEscOutput.value = out < 0 ? 0 : out + 1;
    const bool valid = hwEscBlockValid();
    UNUSED(valid);
    for (uint8_t i = 0; i < HwEsc::S_COUNT; i++)
    {
        const HwEscLuaField &f = hwEscFields[i];
        const uint8_t raw = hwEscGetRaw(i);
        if (f.selection)
            ((selectionParameter *)f.param)->value = raw;
        else
            ((int8Parameter *)f.param)->properties.u.value = raw + f.shift;

    }
    UNUSED(valid);
    const bool prog = hwEscInProgMode();
    luaHwEscProg.common.name = prog ? "Exit Prog Mode" : "Program ESC";
    // Always visible: the radio's Lua script doesn't notice fields appearing later
    UNUSED(prog);
    luaHwEscLastReset.value = hwEscLastReset();
    LUA_FIELD_VISIBLE(luaHwEscLastReset, hwEscLastReset()[0] != '\0')
    luaHwEscWrite.common.name = hwEscIsDirty() ? "Write to ESC *" : "Write to ESC";
    hwEscBuildRaw();
}


//---------------------------- PN Racing servo ---------------------------

static folderParameter luaPnFolder = {
    {"PN Servo", CRSF_FOLDER},
};

static selectionParameter luaPnOutput = {
    {"Servo Output", CRSF_TEXT_SELECTION},
    0, // value
    hwEscOutputs,
    STR_EMPTYSPACE
};

static commandParameter luaPnProg = {
    {"Program Mode", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaPnRead = {
    {"Read Servo", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

static commandParameter luaPnWrite = {
    {"Write to Servo", CRSF_COMMAND},
    lcsIdle, // step
    STR_EMPTYSPACE
};

#define PN_U8(var, name, mn, mx, units) \
    static int8Parameter var = {{name, CRSF_UINT8}, {{(uint8_t)(mn), (uint8_t)(mn), (uint8_t)(mx)}}, units};
#define PN_SEL(var, name, opts) \
    static selectionParameter var = {{name, CRSF_TEXT_SELECTION}, 0, opts, STR_EMPTYSPACE};

PN_U8(luaPnAngle, "Servo Angle", 0, 255, "deg")
static int8Parameter luaPnNeutral = {{"Neutral", CRSF_INT8}, {.s = {0, -128, 127}}, STR_EMPTYSPACE};
PN_U8(luaPnPower, "PWM Power", 0, 100, "%")
PN_U8(luaPnDamping, "Damping", 0, 255, STR_EMPTYSPACE)
PN_SEL(luaPnSensitivity, "Sensitivity", "Ultra High;High;Medium;Low")
PN_SEL(luaPnMode, "Input Mode", "Normal;Futaba SR;Sanwa SSR")
PN_SEL(luaPnInvert, "Inversion", "Off;On")
PN_SEL(luaPnSoftStart, "Soft Start", "Off;On")
PN_SEL(luaPnLost, "Signal Lost", "Release;Keep Pos;Neutral")
PN_SEL(luaPnOverload, "Overload Prot", "Off;On")
PN_U8(luaPnOl1Time, "OL1 Time", 0, 250, "x0.1s")
PN_U8(luaPnOl1Power, "OL1 Power", 0, 100, "%")
PN_U8(luaPnOl2Time, "OL2 Time", 0, 250, "x0.1s")
PN_U8(luaPnOl2Power, "OL2 Power", 0, 100, "%")
PN_U8(luaPnOl3Time, "OL3 Time", 0, 250, "x0.1s")
PN_U8(luaPnOl3Power, "OL3 Power", 0, 100, "%")

// Same order as PnServo::Setting
static propertiesCommon *const pnFields[PnServo::P_COUNT] = {
    &luaPnAngle.common, &luaPnNeutral.common, &luaPnPower.common, &luaPnDamping.common,
    &luaPnSensitivity.common,
    &luaPnMode.common, &luaPnInvert.common, &luaPnSoftStart.common, &luaPnLost.common,
    &luaPnOverload.common,
    &luaPnOl1Time.common, &luaPnOl1Power.common, &luaPnOl2Time.common, &luaPnOl2Power.common,
    &luaPnOl3Time.common, &luaPnOl3Power.common,
};

static uint32_t pnResultAt;

// Hidden field read by the "PN Servo" tool script, so it gets everything in one request:
// [state+'0'] [valid '0'/'1'] [dirty '0'/'1'] [output+'0'] [prog mode '0'/'1'] then two hex
// digits per setting (value - min: Neutral +128, others as is), then the status message
static char pnRawValue[5 + 2 * PnServo::P_COUNT + 32];
static stringParameter luaPnRaw = {
    {"PN Raw", (crsf_value_type_e)(CRSF_INFO | CRSF_FIELD_HIDDEN)},
    pnRawValue
};

static void pnBuildRaw()
{
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    char *p = pnRawValue;
    const int8_t out = pnServoGetOutput();
    *p++ = '0' + pnServoGetState();
    *p++ = pnServoBlockValid() ? '1' : '0';
    *p++ = pnServoIsDirty() ? '1' : '0';
    *p++ = '0' + (out < 0 ? 0 : out + 1);
    *p++ = hwEscInProgMode() ? '1' : '0';
    for (uint8_t i = 0; i < PnServo::P_COUNT; i++)
    {
        const uint8_t v = (uint8_t)(pnServoGet(i) + (i == PnServo::P_NEUTRAL ? 128 : 0));
        *p++ = HEX_DIGITS[v >> 4];
        *p++ = HEX_DIGITS[v & 15];
    }
    strncpy(p, pnServoGetMessage(), sizeof(pnRawValue) - (p - pnRawValue) - 1);
    pnRawValue[sizeof(pnRawValue) - 1] = '\0';
}

static void luaparamPnOutput(propertiesCommon *item, uint8_t arg)
{
    UNUSED(item);
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        rx_config_pwm_t pwm;
        pwm.raw = config.GetPwmChannel(ch)->raw;
        const bool want = (arg != 0) && (ch == arg - 1);
        if (pwm.val.pnServo != want)
        {
            pwm.val.pnServo = want;
            config.SetPwmChannelRaw(ch, pwm.raw);
        }
    }
}

static void pnLoadFields()
{
    const int8_t out = pnServoGetOutput();
    luaPnOutput.value = out < 0 ? 0 : out + 1;
    const bool prog = hwEscInProgMode();
    const bool valid = pnServoBlockValid();
    luaPnProg.common.name = prog ? "Exit Prog Mode" : "Program Mode";
    // Always visible: the radio's Lua script doesn't notice fields appearing later
    UNUSED(prog);
    luaPnWrite.common.name = pnServoIsDirty() ? "Write to Servo *" : "Write to Servo";
    for (uint8_t i = 0; i < PnServo::P_COUNT; i++)
    {
        propertiesCommon *f = pnFields[i];
        const int v = pnServoGet(i);
        const uint8_t t = f->type & CRSF_FIELD_TYPE_MASK;
        if (t == CRSF_TEXT_SELECTION)
            ((selectionParameter *)f)->value = v;
        else if (t == CRSF_INT8)
            ((int8Parameter *)f)->properties.s.value = v;
        else
            ((int8Parameter *)f)->properties.u.value = v;
    }
    UNUSED(valid);
    pnBuildRaw();
}

static uint8_t sanitizePwmMode(uint8_t mode)
{
    return OPT_PWM_OUT_ONLY && mode >= somSerial ? som50Hz : mode;
}

void RXEndpoint::loadMappingChannelFields()
{
    const rx_config_pwm_t *pwmCh = config.GetPwmChannel(luaMappingChannelOut.properties.u.value - 1);
    setUint8Value(&luaMappingChannelIn, pwmCh->val.inputChannel + 1);
    setTextSelectionValue(&luaMappingOutputMode, sanitizePwmMode(pwmCh->val.mode));
    setTextSelectionValue(&luaMappingInverted, pwmCh->val.inverted);
    setTextSelectionValue(&luaMappingStretch, pwmCh->val.stretched);
    setTextSelectionValue(&luaMappingFutabaSR, pwmCh->val.narrow);
    LUA_FIELD_VISIBLE(luaMappingFutabaSR, pwmCh->val.mode <= som400Hz)
    setTextSelectionValue(&luaMappingFailsafeMode, pwmCh->val.failsafeMode);
    setUint16Value(&luaMappingFailsafePos, pwmCh->val.failsafe + US_CHANNEL_VALUE_MIN);
    LUA_FIELD_VISIBLE(luaMappingFailsafePos, pwmCh->val.failsafeMode == PWMFAILSAFE_SET_POSITION)
}

void RXEndpoint::luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg)
{
    // arg is 1-based and indexes GPIO_PIN_PWM_OUTPUTS, which may have fewer than PWM_MAX_CHANNELS entries
    arg = constrain(arg, 1, GPIO_PIN_PWM_OUTPUTS_COUNT);

    bool sclAssigned = false;
    bool sdaAssigned = false;
#if defined(PLATFORM_ESP32)
    bool serial1rxAssigned = false;
    bool serial1txAssigned = false;
#endif

    const char *no1Option    = ";";
    const char *no2Options   = ";;";
    const char *serial_RX    = ";Serial RX";
    const char *serial_TX    = ";Serial TX";
    const char *i2c_SCL      = ";I2C SCL;";
    const char *i2c_SDA      = ";;I2C SDA";
    const char *i2c_BOTH     = ";I2C SCL;I2C SDA";
#if defined(PLATFORM_ESP32)
    const char *serial1_RX   = ";Serial2 RX;";
    const char *serial1_TX   = ";;Serial2 TX";
    const char *serial1_BOTH = ";Serial2 RX;Serial2 TX";
    const char *dshot        = ";DShot;DShot 3D";
#endif

    const char *pModeString;


    // find out if use once only modes have already been assigned
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
      if (ch == (arg -1))
        continue;

      eServoOutputMode mode = (eServoOutputMode)config.GetPwmChannel(ch)->val.mode;

      if (mode == somSCL)
        sclAssigned = true;

      if (mode == somSDA)
        sdaAssigned = true;

#if defined(PLATFORM_ESP32)
      if (mode == somSerial1RX)
        serial1rxAssigned = true;

      if (mode == somSerial1TX)
        serial1txAssigned = true;
#endif
    }

    setUint8Value(&luaMappingChannelOut, arg);

    // When the selected output channel changes, update the available PWM modes for that pin
    // Truncate the select options before the ; following On/Off
    pwmModes[50] = '\0';

#if defined(PLATFORM_ESP32)
    // DShot output (2 options)
    // ;DShot;DShot3D
    if (GPIO_PIN_PWM_OUTPUTS[arg-1] != 0)   // DShot doesn't work with GPIO0, exclude it
    {
        pModeString = dshot;
    }
    else
#endif
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);

    // SerialIO outputs (1 option)
    // ;[Serial RX] | [Serial TX]
    if (!OPT_PWM_OUT_ONLY && GPIO_PIN_PWM_OUTPUTS[arg-1] == U0RXD_GPIO_NUM)
    {
        pModeString = serial_RX;
    }
    else if (!OPT_PWM_OUT_ONLY && GPIO_PIN_PWM_OUTPUTS[arg-1] == U0TXD_GPIO_NUM)
    {
        pModeString = serial_TX;
    }
    else
    {
        pModeString = no1Option;
    }
    strcat(pwmModes, pModeString);

    // I2C pins (2 options)
    // ;[I2C SCL] ;[I2C SDA]
    if (!OPT_PWM_OUT_ONLY && (GPIO_PIN_SCL != UNDEF_PIN || GPIO_PIN_SDA != UNDEF_PIN))
    {
        // If the target defines SCL/SDA then those pins MUST be used
        if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SCL)
        {
            pModeString = i2c_SCL;
        }
        else if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SDA)
        {
            pModeString = i2c_SDA;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else if (!OPT_PWM_OUT_ONLY)
    {
        // otherwise allow any pin to be either SCL or SDA but only once
        if (sclAssigned && !sdaAssigned)
        {
            pModeString = i2c_SDA;
        }
        else if (sdaAssigned && !sclAssigned)
        {
            pModeString = i2c_SCL;
        }
        else if (!sclAssigned && !sdaAssigned)
        {
            pModeString = i2c_BOTH;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);

    // nothing to do for unsupported somPwm mode
    strcat(pwmModes, no1Option);

#if defined(PLATFORM_ESP32)
    // secondary Serial pins (2 options)
    // ;[SERIAL2 RX] ;[SERIAL2_TX]
    if (!OPT_PWM_OUT_ONLY && (GPIO_PIN_SERIAL1_RX != UNDEF_PIN || GPIO_PIN_SERIAL1_TX != UNDEF_PIN))
    {
        // If the target defines Serial2 RX/TX then those pins MUST be used
        if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SERIAL1_RX)
        {
            pModeString = serial1_RX;
        }
        else if (GPIO_PIN_PWM_OUTPUTS[arg-1] == GPIO_PIN_SERIAL1_TX)
        {
            pModeString = serial1_TX;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else if (!OPT_PWM_OUT_ONLY)
    {   // otherwise allow any pin to be either RX or TX but only once
        if (serial1txAssigned && !serial1rxAssigned)
        {
            pModeString = serial1_RX;
        }
        else if (serial1rxAssigned && !serial1txAssigned)
        {
            pModeString = serial1_TX;
        }

        else if (!serial1rxAssigned && !serial1txAssigned)
        {
            pModeString = serial1_BOTH;
        }
        else
        {
            pModeString = no2Options;
        }
    }
    else
    {
        pModeString = no2Options;
    }
    strcat(pwmModes, pModeString);
#endif

    // trim off trailing semicolons (assumes pwmModes has at least 1 non-semicolon)
    for (auto lastPos = strlen(pwmModes)-1; pwmModes[lastPos] == ';'; lastPos--)
    {
        pwmModes[lastPos] = '\0';
    }

    // update the related fields to represent the selected channel
    loadMappingChannelFields();
}

static void luaparamMappingChannelIn(propertiesCommon *item, uint8_t arg)
{
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.inputChannel = arg - 1; // convert 1-16 -> 0-15

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void configureSerialPin(uint8_t sibling, uint8_t oldMode, uint8_t newMode)
{
  for (int ch=0 ; ch<GPIO_PIN_PWM_OUTPUTS_COUNT ; ch++)
  {
    if (GPIO_PIN_PWM_OUTPUTS[ch] == sibling)
    {
      // Retain as much of the sibling's current config as possible
      rx_config_pwm_t siblingPinConfig;
      siblingPinConfig.raw = config.GetPwmChannel(ch)->raw;

      // If the new mode is serial, the sibling is also forced to serial
      if (newMode == somSerial)
      {
        siblingPinConfig.val.mode = somSerial;
      }
      // If the new mode is not serial, and the sibling is serial, set the sibling to PWM (50Hz)
      else if (siblingPinConfig.val.mode == somSerial)
      {
        siblingPinConfig.val.mode = som50Hz;
      }

      config.SetPwmChannelRaw(ch, siblingPinConfig.raw);
      break;
    }
  }

  if (oldMode != newMode)
  {
    deferExecutionMillis(100, [](){
      reconfigureSerial();
    });
  }
}

static void luaparamMappingOutputMode(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  uint8_t oldMode = newPwmCh.val.mode;
  newPwmCh.val.mode = sanitizePwmMode(arg);

  // Check if pin == 1/3 and do other pin adjustment accordingly
  if (GPIO_PIN_PWM_OUTPUTS[ch] == 1)
  {
    configureSerialPin(3, oldMode, newPwmCh.val.mode);
  }
  else if (GPIO_PIN_PWM_OUTPUTS[ch] == 3)
  {
    configureSerialPin(1, oldMode, newPwmCh.val.mode);
  }
  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingInverted(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.inverted = arg;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingStretch(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.stretched = arg;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingFutabaSR(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.narrow = arg;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingFailsafeMode(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  if (arg > PWMFAILSAFE_LAST_POSITION)
  {
    return;
  }
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.failsafeMode = arg;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

static void luaparamMappingFailsafePos(propertiesCommon *item, int32_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.val.failsafe = constrain(arg, US_CHANNEL_VALUE_MIN, US_CHANNEL_VALUE_MAX) - US_CHANNEL_VALUE_MIN;

  config.SetPwmChannelRaw(ch, newPwmCh.raw);
}

void RXEndpoint::luaparamSetFailsafe(propertiesCommon *item, uint8_t arg)
{
  commandStep_e newStep;
  const char *msg;
  if (arg == lcsClick)
  {
    newStep = lcsAskConfirm;
    msg = "Set failsafe to curr?";
  }
  else if (arg == lcsConfirmed)
  {
    // This is generally not seen by the user, since we'll disconnect to commit config
    // and the handset will send another lcdQuery that will overwrite it with idle
    newStep = lcsExecuting;
    msg = "Setting failsafe";
    servoCurrentToFailsafeConfig();
  }
  else
  {
    newStep = lcsIdle;
    msg = STR_EMPTYSPACE;
  }

  sendCommandResponse((commandParameter *)item, newStep, msg);
}

void RXEndpoint::luaparamPnCommand(propertiesCommon *item, uint8_t arg)
{
  commandParameter *cmd = (commandParameter *)item;
  const bool isWrite = cmd == &luaPnWrite;
  bool started = false;

  switch (arg)
  {
  case lcsClick:
    if (isWrite && pnServoBlockValid())
    {
      sendCommandResponse(cmd, lcsAskConfirm, "Write to servo?");
      return;
    }
    started = isWrite ? pnServoStartWrite() : pnServoStartRead();
    break;
  case lcsConfirmed:
    started = pnServoStartWrite();
    break;
  case lcsCancel:
    pnResultAt = 0;
    sendCommandResponse(cmd, lcsIdle, STR_EMPTYSPACE);
    return;
  default:
    break;
  }

  if (started)
    pnResultAt = 0;

  if (pnServoGetState() == PNS_BUSY)
  {
    sendCommandResponse(cmd, lcsExecuting, pnServoGetMessage());
    return;
  }
  if (arg == lcsClick || arg == lcsConfirmed || pnResultAt == 0)
  {
    pnResultAt = millis();
    pnLoadFields();
  }
  if (millis() - pnResultAt < 2000)
    sendCommandResponse(cmd, lcsExecuting, pnServoGetMessage());
  else
    sendCommandResponse(cmd, lcsIdle, pnServoGetMessage());
}

void RXEndpoint::luaparamHwEscCommand(propertiesCommon *item, uint8_t arg)
{
  commandParameter *cmd = (commandParameter *)item;
  const bool isWrite = cmd == &luaHwEscWrite;
  bool started = false;

  if (cmd == &luaHwEscSaveBackup || cmd == &luaHwEscLoadBackup)
  {
    const bool save = cmd == &luaHwEscSaveBackup;
    if (arg == lcsClick)
    {
      if (save)
        sendCommandResponse(cmd, lcsAskConfirm, hwEscHasBackup() ? "Overwrite backup?" : "Save backup?");
      else
        sendCommandResponse(cmd, lcsAskConfirm, "Load backup?");
      return;
    }
    if (arg == lcsConfirmed)
    {
      if (save)
        hwEscSaveBackup();
      else
        hwEscLoadBackup();
      hwEscLoadFields();
      hwEscResultAt = millis();
    }
    if (arg != lcsCancel && millis() - hwEscResultAt < 2000)
      sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
    else
      sendCommandResponse(cmd, lcsIdle, hwEscGetMessage());
    return;
  }

  if (cmd == &luaHwEscDefaults)
  {
    if (arg == lcsClick)
    {
      sendCommandResponse(cmd, lcsAskConfirm, "Load factory defaults?");
      return;
    }
    if (arg == lcsConfirmed)
    {
      hwEscLoadDefaults();
      hwEscLoadFields();
      hwEscResultAt = millis();
    }
    if (arg != lcsCancel && millis() - hwEscResultAt < 2000)
      sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
    else
      sendCommandResponse(cmd, lcsIdle, hwEscGetMessage());
    return;
  }

  if (cmd == &luaHwEscProg || cmd == &luaPnProg)
  {
    if (arg == lcsClick)
    {
      if (hwEscInProgMode())
        hwEscExitProgMode();
      else
        hwEscRequestProgMode();
      hwEscLoadFields();
      pnLoadFields();
      sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
      hwEscResultAt = millis();
    }
    else if (arg == lcsQuery && millis() - hwEscResultAt < 2000)
      sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
    else
      sendCommandResponse(cmd, lcsIdle, hwEscGetMessage());
    return;
  }

  switch (arg)
  {
  case lcsClick:
    if (isWrite && hwEscBlockValid())
    {
      sendCommandResponse(cmd, lcsAskConfirm, "Write to ESC?");
      return;
    }
    started = isWrite ? hwEscStartWrite() : hwEscStartRead();
    break;
  case lcsConfirmed:
    started = hwEscStartWrite();
    break;
  case lcsCancel:
    hwEscResultAt = 0;
    sendCommandResponse(cmd, lcsIdle, STR_EMPTYSPACE);
    return;
  default:
    break;
  }

  if (started)
    hwEscResultAt = 0;

  const HwEscState st = hwEscGetState();
  if (st == HWESC_BUSY)
  {
    sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
    return;
  }
  if (arg == lcsClick || arg == lcsConfirmed || hwEscResultAt == 0)
  {
    // Show the result for a moment before closing
    hwEscResultAt = millis();
    hwEscLoadFields();
  }
  if (millis() - hwEscResultAt < 2000)
    sendCommandResponse(cmd, lcsExecuting, hwEscGetMessage());
  else
    sendCommandResponse(cmd, lcsIdle, hwEscGetMessage());
}

static void luaparamSetPower(propertiesCommon* item, uint8_t arg)
{
  UNUSED(item);
  uint8_t newPower = arg + POWERMGNT::getMinPower();
  if (newPower > POWERMGNT::getMaxPower())
  {
    newPower = PWR_MATCH_TX;
  }

  config.SetPower(newPower);
  // POWERMGNT::setPower() will be called in updatePower() in the main loop
}

void RXEndpoint::registerParameters()
{
  registerParameter(&luaSerialProtocol, [](propertiesCommon* item, uint8_t arg){
    config.SetSerialProtocol((eSerialProtocol)arg);
    if (config.IsModified()) {
      deferExecutionMillis(100, [](){
        reconfigureSerial();
      });
    }
  });

#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    registerParameter(&luaSerial1Protocol, [](propertiesCommon* item, uint8_t arg){
      config.SetSerial1Protocol((eSerial1Protocol)arg);
      if (config.IsModified()) {
        deferExecutionMillis(100, [](){
          reconfigureSerial1();
        });
      }
    });
  }
#endif

  registerParameter(&luaSBUSFailsafeMode, [](propertiesCommon* item, uint8_t arg){
    config.SetFailsafeMode((eFailsafeMode)arg);
  });

  registerParameter(&luaTargetSysId, [](propertiesCommon* item, uint8_t arg){
    config.SetTargetSysId((uint8_t)arg);
  });
  registerParameter(&luaSourceSysId, [](propertiesCommon* item, uint8_t arg){
    config.SetSourceSysId((uint8_t)arg);
  });

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    registerParameter(&luaAntennaMode, [](propertiesCommon* item, uint8_t arg){
      config.SetAntennaMode(arg);
    });
  }

  if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
  {
    registerParameter(&luaAntennaGroup, [](propertiesCommon* item, uint8_t arg){
      config.SetAntennaGroup(arg);
    });
  }

  if (POWERMGNT::getMinPower() != POWERMGNT::getMaxPower())
  {
    filterOptions(&luaTlmPower, POWERMGNT::getMinPower(), POWERMGNT::getMaxPower(), strPowerLevels);
    strcat(strPowerLevels, ";MatchTX ");
    registerParameter(&luaTlmPower, &luaparamSetPower);
  }

  // Teamrace
  registerParameter(&luaTeamraceFolder);
  registerParameter(&luaTeamraceChannel, [](propertiesCommon* item, uint8_t arg) {
    config.SetTeamraceChannel(arg + AUX2);
  }, luaTeamraceFolder.common.id);
  registerParameter(&luaTeamracePosition, [](propertiesCommon* item, uint8_t arg) {
    config.SetTeamracePosition(arg);
  }, luaTeamraceFolder.common.id);

  if (OPT_HAS_SERVO_OUTPUT)
  {
    luaMappingChannelOut.properties.u.max = std::min<int>(GPIO_PIN_PWM_OUTPUTS_COUNT, PWM_MAX_CHANNELS);
    luaparamMappingChannelOut(&luaMappingOutputMode.common, luaMappingChannelOut.properties.u.value);
    registerParameter(&luaMappingFolder);
    registerParameter(&luaMappingChannelOut, [&](propertiesCommon* item, uint8_t arg) {
        luaparamMappingChannelOut(item, arg);
    }, luaMappingFolder.common.id);
    registerParameter(&luaMappingChannelIn, &luaparamMappingChannelIn, luaMappingFolder.common.id);
    registerParameter(&luaMappingOutputMode, &luaparamMappingOutputMode, luaMappingFolder.common.id);
    registerParameter(&luaMappingInverted, &luaparamMappingInverted, luaMappingFolder.common.id);
    registerParameter(&luaMappingStretch, &luaparamMappingStretch, luaMappingFolder.common.id);
    registerParameter(&luaMappingFutabaSR, &luaparamMappingFutabaSR, luaMappingFolder.common.id);
    registerParameter(&luaMappingFailsafeMode, &luaparamMappingFailsafeMode, luaMappingFolder.common.id);
    registerParameter(&luaMappingFailsafePos, &luaparamMappingFailsafePos, luaMappingFolder.common.id);
    registerParameter(&luaSetFailsafe, [&](propertiesCommon* item, uint8_t arg) {
        luaparamSetFailsafe(item, arg);
    });

  }

  registerParameter(&luaBindStorage, [](propertiesCommon* item, uint8_t arg) {
    config.SetBindStorage((rx_config_bindstorage_t)arg);
  });
  registerParameter(&luaBindMode, [this](propertiesCommon* item, uint8_t arg){
    // Complete when TX polls for status i.e. going back to idle, because we're going to lose connection
    if (arg == lcsQuery) {
      deferExecutionMillis(200, EnterBindingModeSafely);
    }
    sendCommandResponse(&luaBindMode, arg < 5 ? lcsExecuting : lcsIdle, arg < 5 ? "Entering..." : "");
  });

  registerParameter(&luaModelNumber);
  registerParameter(&luaELRSversion);

  if (OPT_HAS_SERVO_OUTPUT)
  {
    // Output choices shared by the Hobbywing ESC and PN servo folders
    {
      char *p = hwEscOutputs + strlen(hwEscOutputs);
      for (uint8_t ch = 1; ch <= GPIO_PIN_PWM_OUTPUTS_COUNT && ch <= PWM_MAX_CHANNELS; ch++)
      {
        p += sprintf(p, ";%u", ch);
      }
    }

    // PN Racing servo programming over the servo signal wire
    registerParameter(&luaPnFolder);
    registerParameter(&luaPnOutput, &luaparamPnOutput, luaPnFolder.common.id);
    registerParameter(&luaPnProg, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaPnFolder.common.id);
    registerParameter(&luaPnRead, [&](propertiesCommon* item, uint8_t arg) {
        luaparamPnCommand(item, arg);
    }, luaPnFolder.common.id);
    for (uint8_t i = 0; i < PnServo::P_COUNT; i++)
    {
      registerParameter(pnFields[i], [i](propertiesCommon* item, int32_t arg) {
          pnServoSet(i, (pnFields[i]->type & CRSF_FIELD_TYPE_MASK) == CRSF_INT8 ? (int8_t)arg : arg);
          pnLoadFields();
      }, luaPnFolder.common.id);
    }
    registerParameter(&luaPnWrite, [&](propertiesCommon* item, uint8_t arg) {
        luaparamPnCommand(item, arg);
    }, luaPnFolder.common.id);
    registerParameter(&luaPnRaw, nullptr, luaPnFolder.common.id);

    // Registered last so the HW ESC tool script can find these by position
    // Hobbywing ESC programming over the throttle output
    registerParameter(&luaHwEscFolder);
    registerParameter(&luaHwEscOutput, &luaparamHwEscOutput, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscProg, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscRead, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    for (uint8_t i = 0; i < HwEsc::S_COUNT; i++)
    {
      registerParameter(hwEscFields[i].param, [i](propertiesCommon* item, int32_t arg) {
          hwEscSetRaw(i, (uint8_t)(arg - hwEscFields[i].shift));
          hwEscLoadFields();
      }, luaHwEscFolder.common.id);
    }
    registerParameter(&luaHwEscWrite, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscDefaults, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscSaveBackup, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscLoadBackup, [&](propertiesCommon* item, uint8_t arg) {
        luaparamHwEscCommand(item, arg);
    }, luaHwEscFolder.common.id);
    registerParameter(&luaHwEscLastReset, nullptr, luaHwEscFolder.common.id);
    // Hidden: everything above in one field, for the HW ESC tool script.
    // Must stay the last registered parameter (the script finds it by the field count).
    registerParameter(&luaHwEscRaw, nullptr, luaHwEscFolder.common.id);
  }
}

static void updateBindModeLabel()
{
  if (config.IsOnLoan())
    luaBindMode.common.name = "Return Model";
  else
    luaBindMode.common.name = "Enter Bind Mode";
}

void RXEndpoint::updateParameters()
{
  setTextSelectionValue(&luaSerialProtocol, config.GetSerialProtocol());
#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    setTextSelectionValue(&luaSerial1Protocol, config.GetSerial1Protocol());
  }
#endif

  setTextSelectionValue(&luaSBUSFailsafeMode, config.GetFailsafeMode());

  if (GPIO_PIN_ANT_CTRL != UNDEF_PIN)
  {
    setTextSelectionValue(&luaAntennaMode, config.GetAntennaMode());
  }

  if (GPIO_PIN_ANT_GROUP != UNDEF_PIN)
  {
    setTextSelectionValue(&luaAntennaGroup, config.GetAntennaGroup());
  }

  if (MinPower != MaxPower)
  {
    // The last item (for MatchTX) will be MaxPower - MinPower + 1
    uint8_t luaPwrVal = (config.GetPower() == PWR_MATCH_TX) ? POWERMGNT::getMaxPower() + 1 : config.GetPower();
    setTextSelectionValue(&luaTlmPower, luaPwrVal - POWERMGNT::getMinPower());
  }

  // Teamrace
  setTextSelectionValue(&luaTeamraceChannel, config.GetTeamraceChannel() - AUX2);
  setTextSelectionValue(&luaTeamracePosition, config.GetTeamracePosition());

  if (OPT_HAS_SERVO_OUTPUT)
  {
    loadMappingChannelFields();
    hwEscLoadFields();
    pnLoadFields();
  }

  if (config.GetModelId() == 255)
  {
    setStringValue(&luaModelNumber, "Off");
  }
  else
  {
    itoa(config.GetModelId(), modelString, 10);
    setStringValue(&luaModelNumber, modelString);
  }
  setTextSelectionValue(&luaBindStorage, config.GetBindStorage());
  updateBindModeLabel();

  if (config.GetSerialProtocol() == PROTOCOL_MAVLINK)
  {
    setUint8Value(&luaSourceSysId, config.GetSourceSysId() == 0 ? 255 : config.GetSourceSysId());  //display Source sysID if 0 display 255 to mimic logic in SerialMavlink.cpp
    setUint8Value(&luaTargetSysId, config.GetTargetSysId() == 0 ? 1 : config.GetTargetSysId());  //display Target sysID if 0 display 1 to mimic logic in SerialMavlink.cpp
    LUA_FIELD_SHOW(luaSourceSysId)
    LUA_FIELD_SHOW(luaTargetSysId)
  }
  else
  {
    LUA_FIELD_HIDE(luaSourceSysId)
    LUA_FIELD_HIDE(luaTargetSysId)
  }
}
#endif
