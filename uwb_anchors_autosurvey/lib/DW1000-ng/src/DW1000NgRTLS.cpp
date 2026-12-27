/*
 * MIT License
 * 
 * Copyright (c) 2018 Michele Biondi, Andrea Salvatori
 * 
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 * 
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 * 
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
*/

#include <Arduino.h>
#include "DW1000NgRTLS.hpp"
#include "DW1000Ng.hpp"
#include "DW1000NgUtils.hpp"
#include "DW1000NgTime.hpp"
#include "DW1000NgRanging.hpp"

static byte SEQ_NUMBER = 0;

namespace DW1000NgRTLS {

    byte increaseSequenceNumber(){
        return ++SEQ_NUMBER;
    }

    void transmitTwrShortBlink() {
        byte Blink[] = {BLINK, SEQ_NUMBER++, 0,0,0,0,0,0,0,0, NO_BATTERY_STATUS | NO_EX_ID, TAG_LISTENING_NOW};
        DW1000Ng::getEUI(&Blink[2]);
        DW1000Ng::setTransmitData(Blink, sizeof(Blink));
        DW1000Ng::startTransmit();
    }

    void transmitRangingInitiation(byte tag_eui[], byte tag_short_address[]) {
        byte RangingInitiation[] = {DATA, SHORT_SRC_LONG_DEST, SEQ_NUMBER++, 0,0, 0,0,0,0,0,0,0,0,  0,0, RANGING_INITIATION, 0,0};
        DW1000Ng::getNetworkId(&RangingInitiation[3]);
        memcpy(&RangingInitiation[5], tag_eui, 8);
        DW1000Ng::getDeviceAddress(&RangingInitiation[13]);
        memcpy(&RangingInitiation[16], tag_short_address, 2);
        DW1000Ng::setTransmitData(RangingInitiation, sizeof(RangingInitiation));
        DW1000Ng::startTransmit();
    }

    void transmitPoll(byte anchor_address[]){
        byte Poll[] = {DATA, SHORT_SRC_AND_DEST, SEQ_NUMBER++, 0,0, 0,0, 0,0 , RANGING_TAG_POLL};
        DW1000Ng::getNetworkId(&Poll[3]);
        memcpy(&Poll[5], anchor_address, 2);
        DW1000Ng::getDeviceAddress(&Poll[7]);
        DW1000Ng::setTransmitData(Poll, sizeof(Poll));
        DW1000Ng::startTransmit();
    }

    void transmitResponseToPoll(byte tag_short_address[]) {
        byte pollAck[] = {DATA, SHORT_SRC_AND_DEST, SEQ_NUMBER++, 0,0, 0,0, 0,0, ACTIVITY_CONTROL, RANGING_CONTINUE, 0, 0};
        DW1000Ng::getNetworkId(&pollAck[3]);
        memcpy(&pollAck[5], tag_short_address, 2);
        DW1000Ng::getDeviceAddress(&pollAck[7]);
        DW1000Ng::setTransmitData(pollAck, sizeof(pollAck));
        DW1000Ng::startTransmit();
    }

    void transmitFinalMessage(byte anchor_address[], uint16_t reply_delay, uint64_t timePollSent, uint64_t timeResponseToPollReceived) {
        /* Calculation of future time */
        byte futureTimeBytes[LENGTH_TIMESTAMP];

	    uint64_t timeFinalMessageSent = DW1000Ng::getSystemTimestamp();
	    timeFinalMessageSent += DW1000NgTime::microsecondsToUWBTime(reply_delay);
        // DX_TIME ignores the low nine bits; advertise the actual scheduled instant.
        timeFinalMessageSent &= ~0x1ffULL;
        DW1000NgUtils::writeValueToBytes(futureTimeBytes, timeFinalMessageSent, LENGTH_TIMESTAMP);
        DW1000Ng::setDelayedTRX(futureTimeBytes);
        timeFinalMessageSent += DW1000Ng::getTxAntennaDelay();

        byte finalMessage[] = {DATA, SHORT_SRC_AND_DEST, SEQ_NUMBER++, 0,0, 0,0, 0,0, RANGING_TAG_FINAL_RESPONSE_EMBEDDED, 
            0,0,0,0,0,0,0,0,0,0,0,0
        };

        DW1000Ng::getNetworkId(&finalMessage[3]);
        memcpy(&finalMessage[5], anchor_address, 2);
        DW1000Ng::getDeviceAddress(&finalMessage[7]);

        DW1000NgUtils::writeValueToBytes(finalMessage + 10, (uint32_t) timePollSent, 4);
        DW1000NgUtils::writeValueToBytes(finalMessage + 14, (uint32_t) timeResponseToPollReceived, 4);
        DW1000NgUtils::writeValueToBytes(finalMessage + 18, (uint32_t) timeFinalMessageSent, 4);
        DW1000Ng::setTransmitData(finalMessage, sizeof(finalMessage));
        DW1000Ng::startTransmit(TransmitMode::DELAYED);
    }

    void transmitRangingConfirm(byte tag_short_address[], byte next_anchor[]) {
        byte rangingConfirm[] = {DATA, SHORT_SRC_AND_DEST, SEQ_NUMBER++, 0,0, 0,0, 0,0, ACTIVITY_CONTROL, RANGING_CONFIRM, next_anchor[0], next_anchor[1]};
        DW1000Ng::getNetworkId(&rangingConfirm[3]);
        memcpy(&rangingConfirm[5], tag_short_address, 2);
        DW1000Ng::getDeviceAddress(&rangingConfirm[7]);
        DW1000Ng::setTransmitData(rangingConfirm, sizeof(rangingConfirm));
        DW1000Ng::startTransmit();
    }

    void transmitActivityFinished(byte tag_short_address[], byte blink_rate[]) {
        /* I send the new blink rate to the tag */
        byte rangingConfirm[] = {DATA, SHORT_SRC_AND_DEST, SEQ_NUMBER++, 0,0, 0,0, 0,0, ACTIVITY_CONTROL, ACTIVITY_FINISHED, blink_rate[0], blink_rate[1]};
        DW1000Ng::getNetworkId(&rangingConfirm[3]);
        memcpy(&rangingConfirm[5], tag_short_address, 2);
        DW1000Ng::getDeviceAddress(&rangingConfirm[7]);
        DW1000Ng::setTransmitData(rangingConfirm, sizeof(rangingConfirm));
        DW1000Ng::startTransmit();
    }

    static uint32_t calculateNewBlinkRate(byte frame[]) {
        uint32_t blinkRate = frame[11] + static_cast<uint32_t>(((frame[12] & 0x3F) << 8));
        byte multiplier = ((frame[12] & 0xC0) >> 6);
        if(multiplier  == 0x01) {
            blinkRate *= 25;
        } else if(multiplier == 0x02) {
            blinkRate *= 1000;
        }

        return blinkRate;
    }

    // Greater than the configured frame-wait timeout and scheduled FINAL delay.
    static constexpr uint32_t radioWaitMs = 80;

    boolean waitForTransmission() {
        const uint32_t startMs = millis();
        while (!DW1000Ng::isTransmitDone()) {
            if (millis() - startMs >= radioWaitMs) {
                DW1000Ng::forceTRxOff();
                DW1000Ng::clearTransmitStatus();
                return false;
            }
            #if defined(ESP8266)
            yield();
            #endif
        }
        DW1000Ng::clearTransmitStatus();
        return true;
    }

    boolean receiveFrame() {
        const uint32_t startMs = millis();
        DW1000Ng::startReceive();
        while (!DW1000Ng::isReceiveDone()) {
            if (DW1000Ng::isReceiveFailed()) {
                DW1000Ng::clearReceiveFailedStatus();
                return false;
            }
            if (DW1000Ng::isReceiveTimeout() || millis() - startMs >= radioWaitMs) {
                DW1000Ng::clearReceiveTimeoutStatus();
                return false;
            }
            #if defined(ESP8266)
            yield();
            #endif
        }
        DW1000Ng::clearReceiveStatus();
        return true;
    }

    static boolean waitForNextRangingStep() {
        return waitForTransmission() && receiveFrame();
    }

    // The compact data frames exchanged by this pair have fixed wire lengths.
    template<size_t N>
    static bool readDataFrame(byte (&frame)[N], byte addressing, byte function) {
        if (DW1000Ng::getReceivedDataLength() != N) {
            return false;
        }
        DW1000Ng::getReceivedData(frame, N);
        const size_t functionOffset = addressing == SHORT_SRC_LONG_DEST ? 15 : 9;
        return functionOffset < N && frame[0] == DATA && frame[1] == addressing &&
               frame[3] == RTLS_APP_ID_LOW && frame[4] == RTLS_APP_ID_HIGH &&
               frame[functionOffset] == function;
    }

    RangeRequestResult tagRangeRequest() {
        transmitTwrShortBlink();
        byte initiation[18];
        if (!waitForNextRangingStep() ||
            !readDataFrame(initiation, SHORT_SRC_LONG_DEST, RANGING_INITIATION)) {
            return {};
        }
        DW1000Ng::setDeviceAddress(DW1000NgUtils::bytesAsValue(&initiation[16], 2));
        return {true, static_cast<uint16_t>(DW1000NgUtils::bytesAsValue(&initiation[13], 2))};
    }

    static RangeResult tagFinishRange(uint16_t anchor, uint16_t replyDelayUs) {
        byte targetAnchor[2];
        DW1000NgUtils::writeValueToBytes(targetAnchor, anchor, 2);
        transmitPoll(targetAnchor);

        byte response[13];
        if (!waitForNextRangingStep() ||
            !readDataFrame(response, SHORT_SRC_AND_DEST, ACTIVITY_CONTROL) ||
            response[10] != RANGING_CONTINUE || memcmp(&response[7], targetAnchor, 2) != 0) {
            return {};
        }
        transmitFinalMessage(targetAnchor, replyDelayUs, DW1000Ng::getTransmitTimestamp(),
                             DW1000Ng::getReceiveTimestamp());

        byte activity[13];
        if (!waitForNextRangingStep() ||
            !readDataFrame(activity, SHORT_SRC_AND_DEST, ACTIVITY_CONTROL) ||
            memcmp(&activity[7], targetAnchor, 2) != 0) {
            return {};
        }
        if (activity[10] == RANGING_CONFIRM) {
            return {true, true, static_cast<uint16_t>(DW1000NgUtils::bytesAsValue(&activity[11], 2)), 0};
        }
        if (activity[10] == ACTIVITY_FINISHED) {
            return {true, false, 0, calculateNewBlinkRate(activity)};
        }
        return {};
    }

    RangeInfrastructureResult tagRangeInfrastructure(uint16_t target_anchor, uint16_t finalMessageDelay) {
        // Preserve chained-anchor exchanges and bound recovery from a repeating peer.
        for (unsigned int i = 0; i < 8; ++i) {
            const RangeResult result = tagFinishRange(target_anchor, finalMessageDelay);
            if (!result.success) {
                return {};
            }
            if (!result.next) {
                if (result.new_blink_rate == 0 || result.new_blink_rate > UINT16_MAX) {
                    return {};
                }
                return {true, static_cast<uint16_t>(result.new_blink_rate)};
            }
            target_anchor = result.next_anchor;
        }
        return {};
    }

    RangeInfrastructureResult tagTwrLocalize(uint16_t finalMessageDelay) {
        const RangeRequestResult request = tagRangeRequest();
        if (!request.success) {
            return {};
        }
        return tagRangeInfrastructure(request.target_anchor, finalMessageDelay);
    }

    RangeAcceptResult anchorRangeAccept(NextActivity next, uint16_t value) {
        byte poll[10];
        if (!receiveFrame() || !readDataFrame(poll, SHORT_SRC_AND_DEST, RANGING_TAG_POLL)) {
            return {};
        }
        const uint64_t pollRx = DW1000Ng::getReceiveTimestamp();
        transmitResponseToPoll(&poll[7]);
        if (!waitForTransmission()) {
            return {};
        }
        const uint64_t responseTx = DW1000Ng::getTransmitTimestamp();

        byte finalFrame[22];
        if (!receiveFrame() ||
            !readDataFrame(finalFrame, SHORT_SRC_AND_DEST, RANGING_TAG_FINAL_RESPONSE_EMBEDDED) ||
            memcmp(&poll[7], &finalFrame[7], 2) != 0) {
            return {};
        }
        const uint64_t finalRx = DW1000Ng::getReceiveTimestamp();
        byte finishValue[2];
        DW1000NgUtils::writeValueToBytes(finishValue, value, 2);
        if (next == NextActivity::RANGING_CONFIRM) {
            transmitRangingConfirm(&poll[7], finishValue);
        } else {
            transmitActivityFinished(&poll[7], finishValue);
        }
        if (!waitForTransmission()) {
            return {};
        }

        // Each embedded timestamp contains the low 32 bits of the DW1000 clock.
        const double range = DW1000NgRanging::computeRangeAsymmetric(
            DW1000NgUtils::bytesAsValue(&finalFrame[10], 4), pollRx, responseTx,
            DW1000NgUtils::bytesAsValue(&finalFrame[14], 4),
            DW1000NgUtils::bytesAsValue(&finalFrame[18], 4), finalRx);
        return {true, DW1000NgRanging::correctRange(range)};
    }
}
