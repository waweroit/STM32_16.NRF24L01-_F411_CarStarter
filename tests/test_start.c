/* Exercise the production request handler with a simulated clock, ADC and outputs. */
#include <stdint.h>
#define HAL_GetTick StartTest_Tick
#define CarSensors_VoltageValid StartTest_VoltageValid
#define CarSensors_Millivolts StartTest_Millivolts
uint32_t StartTest_Tick(void);
#include "../Core/Src/CarStarter.c"

#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
static uint32_t tick;
static bool keyOn, pulseOn, adcValid;
static uint16_t voltage;
uint32_t StartTest_Tick(void) { return tick; }
bool StartTest_VoltageValid(uint32_t now) { (void)now; return adcValid; }
uint16_t StartTest_Millivolts(void) { return voltage; }
bool UsbDebug_IsVerbose(void) { return false; }
void DebugPrintf(const char *format, ...) { (void)format; }
void Debug(const char *message) { (void)message; }
void UsbDebug_SetVerbose(bool enabled) { (void)enabled; }
void DebugMessage(const char *direction, uint8_t source, uint8_t destination,
                  uint8_t type, const uint8_t *payload, uint16_t length)
{
    (void)direction; (void)source; (void)destination; (void)type; (void)payload; (void)length;
}
static void TestKey(bool on) { keyOn=on; }
static void TestButton(bool on) { pulseOn=on; }

int StartRequestTests(W25Q_HandleTypeDef *device)
{
    CHECK(CarStorage_Init(device));
    CarEngineIo io={TestKey,TestButton,EngineResult};
    CarEngine_Init(&engine,&io,CarStorage_Get()->stopSeconds);
    engine.status=CAR_ENGINE_STOPPED;
    secure.localSessionId=2u;
    window=1u; cycleAt=0u; tick=100u;
    adcValid=true; voltage=12200u;
    CommunicationMessage_t message={.payloadLength=11u};
    Car_Put32(message.payload,secure.localSessionId);
    Car_Put16(message.payload+4,window);
    Car_Put32(message.payload+6,42u);
    uint32_t request=0u;

    message.payload[10]=31u;
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_BAD_REQUEST);
    message.payload[10]=10u;
    adcValid=false;
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_SENSOR_ERROR);
    CHECK(!keyOn && !pulseOn && !CarStorage_Get()->lastStartRequest);

    adcValid=true;
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_ACCEPTED && request==42u);
    CHECK(keyOn && !pulseOn && engine.timeoutSeconds==600u);
    CHECK(CarStorage_Init(device));
    CHECK(CarStorage_Get()->lastStartRequest==42u && CarStorage_Get()->stopSeconds==600u);
    const uint32_t pulseAt=tick+CAR_KEY_SETTLE_MS;
    const uint32_t pulseEnd=pulseAt+CAR_BUTTON_PULSE_MS;
    CarEngine_Process(&engine,pulseAt,12200u,true); CHECK(keyOn && pulseOn);
    CarEngine_Process(&engine,pulseEnd-1u,14200u,true); CHECK(keyOn && pulseOn);
    CarEngine_Process(&engine,pulseEnd,14200u,true); CHECK(keyOn && !pulseOn);
    CHECK(keyOn && !pulseOn && resultCount==0u);
    const uint32_t startVerifiedAt=pulseEnd+1000u;
    CarEngine_Process(&engine,startVerifiedAt,14200u,true);
    CHECK(!keyOn && engine.autoStop && CarEngine_Remaining(&engine,startVerifiedAt)==600u);
    CHECK(resultCount==1u && results[resultHead].code==CAR_RESULT_STARTED && results[resultHead].request==42u);
    CHECK(reporting && reportStep==REPORT_TELEMETRY);

    CarEngine_Init(&engine,&io,CarStorage_Get()->stopSeconds);
    engine.status=CAR_ENGINE_STOPPED;
    message.payload[10]=20u;
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_DUPLICATE);
    CHECK(!keyOn && !pulseOn && CarStorage_Get()->stopSeconds==600u);

    /* The clock may cross the end of the token while flash is being written. */
    Car_Put32(message.payload+6,43u);
    tick=CAR_LISTEN_MS;
    CHECK(StartFromMessage(&message,tick-1u,&request)==CAR_RESULT_STALE_WINDOW);
    CHECK(!keyOn && !pulseOn && engine.timeoutSeconds==1200u);

    /* Legacy START continues to use the persisted time. */
    tick=600u;
    message.payloadLength=10u;
    Car_Put32(message.payload+6,44u);
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_ACCEPTED);
    CHECK(keyOn && !pulseOn && engine.timeoutSeconds==1200u);

    CarStorage_UseRam();
    CarEngine_Init(&engine,&io,CarStorage_Get()->stopSeconds);
    engine.status=CAR_ENGINE_STOPPED;
    message.payloadLength=11u;
    Car_Put32(message.payload+6,45u);
    message.payload[10]=5u;
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_ACCEPTED && request==45u);
    CHECK(keyOn && !pulseOn && engine.timeoutSeconds==300u);
    CHECK(StartFromMessage(&message,tick,&request)==CAR_RESULT_DUPLICATE);
    CHECK(CarStorage_Init(device) && CarStorage_Get()->lastStartRequest==44u);
    return 0;
}

typedef struct {
    SecureProtocolContext_t receiver;
    CommunicationLinkStatus_t sendStatus;
    unsigned sends;
    SecureMessageType_t type;
    uint8_t length, payload[SECURE_MAX_PAYLOAD_SIZE];
} TestRadio;

static CommunicationLinkStatus_t TestSendFrame(void *context,
        const CommunicationPhysicalAddress_t *address, const uint8_t *frame, uint8_t length, uint32_t timeout)
{
    (void)address; (void)timeout;
    TestRadio *test=context;
    ++test->sends;
    uint8_t source;
    if (SecureProtocol_ProcessFrame(&test->receiver,frame,length,&test->type,test->payload,
            sizeof(test->payload),&test->length,&source)!=SECURE_PROTOCOL_OK ||
        source!=Self()->deviceId) return COMMUNICATION_LINK_ERROR;
    return test->sendStatus;
}

static CommunicationLinkStatus_t TestReceiveFrame(void *context,
        uint8_t *frame, uint8_t capacity, uint8_t *length)
{
    (void)context; (void)frame; (void)capacity;
    *length=0u;
    return COMMUNICATION_LINK_OK;
}

int CarWindowTrafficTests(void)
{
    TestRadio test={.sendStatus=COMMUNICATION_LINK_MAX_RETRY};
    CommunicationLink_t link={&test,TestSendFrame,TestReceiveFrame};
    CHECK(CarStorage_Init(NULL));
    CHECK(SecureCommunication_Init(&secure,Self()->deviceId,Self()->deviceKey));
    CHECK(SecureCommunication_AuthorizePeer(&secure,Root()->deviceId,Root()->deviceKey));
    CHECK(SecureProtocol_Init(&test.receiver,Root()->deviceId,0x102u,Root()->deviceKey)==SECURE_PROTOCOL_OK);
    CHECK(SecureProtocol_AddPeer(&test.receiver,Self()->deviceId,Self()->deviceKey)==SECURE_PROTOCOL_OK);
    CHECK(Communication_Init(&communication,&secure,&link));
    CHECK(Communication_AddRoute(&communication,Root()->deviceId,Root()->nrfAddress,NRF_LINK_ADDRESS_SIZE));
    CarEngineIo io={TestKey,TestButton,EngineResult};
    CarEngine_Init(&engine,&io,CarStorage_Get()->stopSeconds);
    CarEngine_SetThresholds(&engine,12960u,12950u);
    radioOk=radioPowered=true;
    radioWindowExpired=false;
    resultHead=resultCount=0u;
    reporting=false;

    uint32_t requestAt=UINT32_MAX-2u;
    cycleAt=requestAt-100u;
    CommunicationMessage_t request={.sourceId=Root()->deviceId,.messageType=MESSAGE_TYPE_CAR_GET_THRESHOLDS};
    Handle(&request,requestAt);
    ProcessThresholdReply(requestAt+CAR_THRESHOLD_REPLY_DELAY_MS-1u);
    CHECK(thresholdReplyPending && Communication_IsTxQueueEmpty(&communication) && test.sends==0u);
    ProcessThresholdReply(requestAt+CAR_THRESHOLD_REPLY_DELAY_MS);
    CHECK(!thresholdReplyPending && communication.txCount==1u && test.sends==0u);

    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_PROCESS_LINK_ERROR);
    CHECK(test.sends==1u && communication.txCount==1u &&
          test.type==MESSAGE_TYPE_CAR_THRESHOLDS && test.length==4u &&
          Car_Get16(test.payload)==12960u && Car_Get16(test.payload+2)==12950u);
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_PROCESS_LINK_ERROR);
    CHECK(test.sends==2u && Communication_IsTxQueueEmpty(&communication));
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_IDLE && test.sends==2u);

    uint8_t start[6]={CAR_MSG_START,CAR_RESULT_STARTED};
    uint8_t stop[10]={CAR_MSG_STOP,CAR_RESULT_STOPPED};
    Car_Put32(start+2,46u); Car_Put32(stop+2,47u); Car_Put32(stop+6,0x102u);
    CHECK(Telemetry(cycleAt+100u));
    CHECK(Communication_SendWithPolicy(&communication,Root()->deviceId,
        MESSAGE_TYPE_CAR_RESULT,start,sizeof(start),COMMUNICATION_TX_KEEP_RESULT));
    CHECK(ReadyMessage());
    CHECK(Communication_SendWithPolicy(&communication,Root()->deviceId,
        MESSAGE_TYPE_CAR_RESULT,stop,sizeof(stop),COMMUNICATION_TX_KEEP_RESULT));
    CHECK(communication.txCount==4u);
    ScheduleThresholdReply(cycleAt+200u);
    ProcessThresholdReply(cycleAt+200u+CAR_THRESHOLD_REPLY_DELAY_MS);
    CHECK(thresholdReplyPending && communication.txCount==4u);

    QueueResult(CAR_MSG_GET_THRESHOLDS,CAR_RESULT_BAD_REQUEST,0u,0u);
    QueueResult(CAR_MSG_START,CAR_RESULT_STARTED,48u,0u);
    communication.rxCount=1u;
    ServiceRadioDeadline(cycleAt+CAR_LISTEN_MS,false);
    CHECK(radioWindowExpired && !thresholdReplyPending && !reporting && communication.rxCount==0u);
    CHECK(communication.txCount==2u && resultCount==1u && results[resultHead].request==48u);

    test.sendStatus=COMMUNICATION_LINK_OK;
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_OK);
    CHECK(test.type==MESSAGE_TYPE_CAR_RESULT && test.length==sizeof(start) &&
          memcmp(test.payload,start,sizeof(start))==0);
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_OK);
    CHECK(test.type==MESSAGE_TYPE_CAR_RESULT && test.length==sizeof(stop) &&
          memcmp(test.payload,stop,sizeof(stop))==0);
    CHECK(Communication_IsTxQueueEmpty(&communication));

    /* A queued retry also expires when a new window replaces the current one. */
    CHECK(RenewRadioWindow(1000u));
    ScheduleThresholdReply(1100u);
    ProcessThresholdReply(1100u+CAR_THRESHOLD_REPLY_DELAY_MS);
    test.sendStatus=COMMUNICATION_LINK_MAX_RETRY;
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_PROCESS_LINK_ERROR);
    CHECK(communication.txCount==1u);
    CHECK(RenewRadioWindow(1000u+CAR_LISTEN_MS));
    CHECK(Communication_IsTxQueueEmpty(&communication) && !thresholdReplyPending && reporting);

    tick=cycleAt+100u;
    request.messageType=MESSAGE_TYPE_CAR_SET_THRESHOLDS;
    request.payloadLength=10u;
    Car_Put32(request.payload,secure.localSessionId);
    Car_Put16(request.payload+4,window);
    Car_Put16(request.payload+6,13060u);
    Car_Put16(request.payload+8,13050u);
    Handle(&request,tick);
    CHECK(thresholdReplyPending && CarStorage_Get()->runningMv==13060u &&
          CarStorage_Get()->stoppedMv==13050u && !CarStorage_IsPersistent());
    ProcessThresholdReply(tick+CAR_THRESHOLD_REPLY_DELAY_MS-1u);
    CHECK(Communication_IsTxQueueEmpty(&communication));
    ProcessThresholdReply(tick+CAR_THRESHOLD_REPLY_DELAY_MS);
    test.sendStatus=COMMUNICATION_LINK_OK;
    CHECK(Communication_ProcessTxOnly(&communication)==COMMUNICATION_OK);
    CHECK(test.type==MESSAGE_TYPE_CAR_THRESHOLDS && test.length==4u &&
          Car_Get16(test.payload)==13060u && Car_Get16(test.payload+2)==13050u);
    CHECK(Communication_IsTxQueueEmpty(&communication));
    return 0;
}
