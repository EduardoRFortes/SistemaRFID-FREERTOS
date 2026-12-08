#ifndef RFIDR200_H
#define RFIDR200_H
#include <PubSubClient.h>
#include <Arduino.h>
// #include <SoftwareSerial.h> // REMOVIDO: Esta linha causa o erro de compilação no ESP32.

enum R200_Command : byte
{
    CMD_GetModuleInfo = 0x03,
    CMD_SinglePollInstruction = 0x22,
    CMD_MultiplePollInstruction = 0x27,
    CMD_StopMultiplePoll = 0x28,
    CMD_SetSelectParameter = 0x0C,
    CMD_GetSelectParameter = 0x0B,
    CMD_SetSendSelectInstruction = 0x12,
    CMD_ReadLabel = 0x39,
    CMD_WriteLabel = 0x49,
    CMD_LockLabel = 0x82,
    CMD_KillTag = 0x65,
    CMD_GetQueryParameters = 0x0D,
    CMD_SetQueryParameters = 0x0E,
    CMD_SetWorkArea = 0x07,
    CMD_GetWorkArea = 0x08,
    CMD_SetWorkingChannel = 0xAB,
    CMD_GetWorkingChannel = 0xAA,
    CMD_SetAutoFrequencyHopping = 0xAD,
    CMD_AcquireTransmitPower = 0xB7,
    CMD_SetTransmitPower = 0xB6,
    CMD_SetTransmitContinuousCarrier = 0xB0,
    CMD_GetReceiverDemodulatorParameters = 0xF1,
    CMD_SetReceiverDemodulatorParameters = 0xF0,
    CMD_TestRFInputBlockingSignal = 0xF2,
    CMD_TestChannelRSSI = 0xF3,
    CMD_ControlIOPort = 0x1A,
    CMD_ModuleSleep = 0x17,
    CMD_SetModuleIdleSleepTime = 0x1D,
    CMD_ExecutionFailure = 0xFF,
};

enum R200_FrameControl : byte
{
    R200_FrameHeader = 0xAA,
    R200_FrameEnd = 0xDD,
};

enum R200_FrameType : byte
{
    FrameType_Command = 0x00,
    FrameType_Response = 0x01,
    FrameType_Notification = 0x02,
};

class RFIDR200
{
public:
    // Construtor para HardwareSerial (o único que usaremos no ESP32)
    RFIDR200(HardwareSerial &serial, uint32_t baudRate);

    // Construtor para SoftwareSerial foi removido para simplificar e corrigir o erro.
    // RFIDR200(SoftwareSerial &serial, uint32_t baudRate);

    void begin();
    bool setTransmitPower(uint16_t power);
    void readTagData(uint32_t accessPassword, uint8_t memBank, uint16_t address, uint16_t length, uint8_t *data);
    void writeTagData(uint32_t accessPassword, uint8_t memBank, uint16_t address, uint16_t length, uint8_t *data);
    void initiateSinglePolling();
    void initiateMultiplePolling(uint16_t count);
    void stopMultiplePolling();
    void setSelectParameter(uint8_t target, uint8_t action, uint8_t memBank, uint32_t pointer, uint8_t maskLength, uint8_t *mask);
    void getSelectParameter(uint8_t *response, size_t length);
    void killTag(uint32_t killPassword);
    bool setQueryParameters(uint8_t startQ, uint8_t minQ, uint8_t maxQ, uint8_t session);
    bool setDemodulatorParameters(uint8_t mixerGain, uint8_t ifGain, uint16_t threshold);
    void lockTag(uint32_t accessPassword, uint16_t lockPayload);
    void setWorkArea(uint8_t region);
    // void getWorkArea(uint8_t *response, size_t length);
    void getWorkArea();
    void setWorkingChannel(uint8_t channelIndex);
    void getWorkingChannel(uint8_t *response, size_t length);
    void setAutomaticFrequencyHopping(bool enable);
    void insertWorkingChannel(uint8_t count, uint8_t *channelList);
    void moduleSleep();
    void moduleIdleMode(bool enable);
    bool getResponse(uint8_t *buffer, size_t length, uint32_t timeout = 1000);
    bool hasValidTag(uint8_t *response);
    int checkErrorCode(uint8_t code);
    void parseTagResponse(uint8_t *response, uint8_t &rssi, uint8_t (&epc)[12]);
    void getModuleInformation();
    void processMqttCommand(PubSubClient &mqttClient, const char *responseTopic, uint8_t *command, size_t length);
    void sendC(uint8_t *command, size_t length);
    void getModuleConfig(R200_Command cmd);
    void setParameters();
    bool readTagUserMemory();

private:
    // Mudado para Stream para ser mais genérico, mas HardwareSerial& também funcionaria.
    Stream &serial;
    uint32_t baudRate;
    // O booleano isHardwareSerial não é mais necessário, simplificando o código.

    void sendCommand(uint8_t *command, size_t length);
    uint8_t calculateChecksum(uint8_t *command, size_t length);
};

#endif // RFIDR200_H
