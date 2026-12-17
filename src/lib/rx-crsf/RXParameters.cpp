#include "targets.h"
#if !defined(UNIT_TEST)
#include "RXEndpoint.h"
#include "FHSS.h"
#include "POWERMGNT.h"
#include "config.h"
#include "IOPins.h"
#include "deferred.h"
#include "devServoOutput.h"
#include "helpers.h"
#include "rxtx_intf.h"
#include "logging.h"

#define RX_HAS_SERIAL1 (GPIO_PIN_SERIAL1_RX != UNDEF_PIN || GPIO_PIN_SERIAL1_TX != UNDEF_PIN || OPT_HAS_SERVO_OUTPUT)
#if defined(HAS_SERIAL3)
#define RX_HAS_SERIAL2 (GPIO_PIN_SERIAL2_RX != UNDEF_PIN || GPIO_PIN_SERIAL2_TX != UNDEF_PIN || OPT_HAS_SERVO_OUTPUT)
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
// The servo modes, offered on every output
#define PWM_MODES_SERVO "50Hz;60Hz;100Hz;160Hz;333Hz;400Hz;10kHzDuty;On/Off"
#define PWM_MODES_SERVO_LEN (sizeof(PWM_MODES_SERVO) - 1)
// Sized for every option: luaparamMappingChannelOut() rebuilds it with the options of the selected output
static char pwmModes[] = PWM_MODES_SERVO ";DShot;DShot 3D;Serial RX;I2C SCL;I2C SDA;;Serial2 RX;Serial2 TX;Serial3 RX;Serial3 TX";

// eSerialProtocol
#define SERIAL_PROTOCOL_OPTIONS "CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;MAVLink;DisplayPort;GPS;Scorpion"
// Rebuilt by updateParameters() with only the protocols the port's pins can run
static char serialProtocolOptions[] = SERIAL_PROTOCOL_OPTIONS;

static selectionParameter luaSerialProtocol = {
    {"Protocol", CRSF_TEXT_SELECTION},
    0, // value
    serialProtocolOptions,
    STR_EMPTYSPACE
};

#if defined(PLATFORM_ESP32)
// eSerial1Protocol, the protocols of Serial2 and Serial3
#define SERIAL1_PROTOCOL_OPTIONS "Off;CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;Tramp;SmartAudio;DisplayPort;GPS;Scorpion"
static char serial1ProtocolOptions[] = SERIAL1_PROTOCOL_OPTIONS;

static selectionParameter luaSerial1Protocol = {
    {"Protocol2", CRSF_TEXT_SELECTION},
    0, // value
    serial1ProtocolOptions,
    STR_EMPTYSPACE
};
#endif

#if defined(HAS_SERIAL3)
static char serial2ProtocolOptions[] = SERIAL1_PROTOCOL_OPTIONS;

static selectionParameter luaSerial2Protocol = {
    {"Protocol3", CRSF_TEXT_SELECTION},
    0, // value
    serial2ProtocolOptions,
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

/**
 * @brief Copy the ';' separated protocol list all into out, leaving empty (so hidden) the protocols that
 * a port with these pins can't run. The selected protocol is always kept so the current setting shows,
 * and a port with no pins yet keeps them all.
 */
static void filterSerialProtocols(char *out, const char *all, uint8_t selected, int8_t rxPin, int8_t txPin,
                                  bool (*canRun)(uint8_t protocol, bool hasRx, bool hasTx))
{
    const bool hasRx = rxPin != UNDEF_PIN;
    const bool hasTx = txPin != UNDEF_PIN;
    auto offered = [&](uint8_t protocol) {
        return (!hasRx && !hasTx) || protocol == selected || canRun(protocol, hasRx, hasTx);
    };

    uint8_t protocol = 0;
    bool keep = offered(protocol);
    char *o = out;
    for (const char *p = all; *p; p++)
    {
        if (*p == ';')
        {
            *o++ = ';';
            keep = offered(++protocol);
        }
        else if (keep)
        {
            *o++ = *p;
        }
    }
    // trim off trailing semicolons
    while (o > out && o[-1] == ';')
        o--;
    *o = '\0';
}

static void updateSerialProtocolOptions()
{
    int8_t rxPin, txPin;
    getPrimarySerialPins(rxPin, txPin);
    filterSerialProtocols(serialProtocolOptions, SERIAL_PROTOCOL_OPTIONS, config.GetSerialProtocol(), rxPin, txPin,
        [](uint8_t protocol, bool hasRx, bool hasTx) { return serialProtocolHasPins((eSerialProtocol)protocol, hasRx, hasTx); });
#if defined(PLATFORM_ESP32)
    filterSerialProtocols(serial1ProtocolOptions, SERIAL1_PROTOCOL_OPTIONS, config.GetSerial1Protocol(),
        getSecondarySerialPin(GPIO_PIN_SERIAL1_RX, somSerial1RX), getSecondarySerialPin(GPIO_PIN_SERIAL1_TX, somSerial1TX),
        [](uint8_t protocol, bool hasRx, bool hasTx) { return serial1ProtocolHasPins((eSerial1Protocol)protocol, hasRx, hasTx); });
#endif
#if defined(HAS_SERIAL3)
    filterSerialProtocols(serial2ProtocolOptions, SERIAL1_PROTOCOL_OPTIONS, config.GetSerial2Protocol(),
        getSecondarySerialPin(GPIO_PIN_SERIAL2_RX, somSerial2RX), getSecondarySerialPin(GPIO_PIN_SERIAL2_TX, somSerial2TX),
        [](uint8_t protocol, bool hasRx, bool hasTx) { return serial1ProtocolHasPins((eSerial1Protocol)protocol, hasRx, hasTx); });
#endif
}

void RXEndpoint::loadMappingChannelFields()
{
    const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
    const rx_config_pwm_t *pwmCh = config.GetPwmChannel(ch);
    setUint8Value(&luaMappingChannelIn, pwmCh->val.inputChannel + 1);
    setTextSelectionValue(&luaMappingOutputMode, pwmCh->getMode());
    setTextSelectionValue(&luaMappingInverted, pwmCh->val.inverted);
    setTextSelectionValue(&luaMappingStretch, pwmCh->val.stretched);
    setTextSelectionValue(&luaMappingFailsafeMode, pwmCh->val.failsafeMode);
    setUint16Value(&luaMappingFailsafePos, pwmCh->val.failsafe + US_CHANNEL_VALUE_MIN);
    LUA_FIELD_VISIBLE(luaMappingFailsafePos, pwmCh->val.failsafeMode == PWMFAILSAFE_SET_POSITION)
}

void RXEndpoint::luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg)
{
    // arg is 1-based and indexes GPIO_PIN_PWM_OUTPUTS, which may have fewer than PWM_MAX_CHANNELS entries
    arg = constrain(arg, 1, GPIO_PIN_PWM_OUTPUTS_COUNT);
    const uint8_t ch = arg - 1;
    setUint8Value(&luaMappingChannelOut, arg);

    // When the selected output changes, rebuild the modes it can use, one option per eServoOutputMode
    // from somDShot on, left empty where not offered
    static const char *const modeLabels[] = {
        "DShot", "DShot 3D", nullptr /* Serial RX or TX */, "I2C SCL", "I2C SDA", "" /* somPwm */,
        "Serial2 RX", "Serial2 TX", "Serial3 RX", "Serial3 TX"
    };
    const uint16_t features = getOutputFeatures(ch);
    pwmModes[PWM_MODES_SERVO_LEN] = '\0';
    for (uint8_t mode = somDShot; mode <= somSerial2TX; mode++)
    {
        strcat(pwmModes, ";");
        if (!isOutputModeAllowed(ch, mode))
            continue;
        // I2C and Serial2/3 RX and TX can only be on one output (Serial is on the UART0 pins anyway)
        bool usedElsewhere = false;
        if (mode > somSerial)
        {
            for (uint8_t other = 0; other < GPIO_PIN_PWM_OUTPUTS_COUNT; other++)
            {
                usedElsewhere |= other != ch && config.GetPwmChannel(other)->getMode() == mode;
            }
        }
        if (usedElsewhere)
            continue;
        if (mode == somSerial)
            strcat(pwmModes, features & OUTPUT_FEATURE_SERIAL_TX ? "Serial TX" : "Serial RX");
        else
            strcat(pwmModes, modeLabels[mode - somDShot]);
    }

    // trim off trailing semicolons (the servo modes are always there)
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

static void luaparamMappingOutputMode(propertiesCommon *item, uint8_t arg)
{
  UNUSED(item);
  const uint8_t ch = luaMappingChannelOut.properties.u.value - 1;
  rx_config_pwm_t newPwmCh;
  newPwmCh.raw = config.GetPwmChannel(ch)->raw;
  newPwmCh.setMode(isOutputModeAllowed(ch, arg) ? arg : som50Hz);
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
  });

#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    registerParameter(&luaSerial1Protocol, [](propertiesCommon* item, uint8_t arg){
      config.SetSerial1Protocol((eSerial1Protocol)arg);
    });
  }
#endif
#if defined(HAS_SERIAL3)
  if (RX_HAS_SERIAL2)
  {
    registerParameter(&luaSerial2Protocol, [](propertiesCommon* item, uint8_t arg){
      config.SetSerial2Protocol((eSerial1Protocol)arg);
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
  updateSerialProtocolOptions();
  setTextSelectionValue(&luaSerialProtocol, config.GetSerialProtocol());
#if defined(PLATFORM_ESP32)
  if (RX_HAS_SERIAL1)
  {
    setTextSelectionValue(&luaSerial1Protocol, config.GetSerial1Protocol());
  }
#endif
#if defined(HAS_SERIAL3)
  if (RX_HAS_SERIAL2)
  {
    setTextSelectionValue(&luaSerial2Protocol, config.GetSerial2Protocol());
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
