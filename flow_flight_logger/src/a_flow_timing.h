#pragma once
#include <stdint.h>

// Single owner: S3 loop(), never the camera core. Only a successful UART
// write advances the watermark. A failed early attempt gets a normal retry.
namespace a_flow {
struct Timing {
    uint64_t sent=0;
    uint32_t early=0,late=0,duplicates=0,failed=0;
    uint32_t lastAgeUs=0,peakAgeUs=0,lastWaitUs=0,peakWaitUs=0;
    static bool live(uint64_t frame,uint64_t now,uint64_t ttl){
        return frame!=0 && frame<=now && now-frame<=ttl;
    }
    static bool eligible(bool alive,uint32_t mode,bool valid,uint8_t quality){
        return alive && (mode==5U || mode==4U) && valid && quality!=0;
    }
    bool allow(uint64_t frame,uint64_t now,uint64_t ttl){
        if(!live(frame,now,ttl))return false;
        if(frame<=sent){++duplicates;return false;}
        return true;
    }
    void commit(uint64_t frame,uint64_t now,bool fast,bool success){
        if(!success){++failed;return;}
        sent=frame;
        if(fast)++early;else ++late;
        lastAgeUs=static_cast<uint32_t>(now-frame);
        if(lastAgeUs>peakAgeUs)peakAgeUs=lastAgeUs;
    }
    void completed(uint64_t ready,uint64_t end){
        if(!ready||end<ready)return;
        lastWaitUs=static_cast<uint32_t>(end-ready);
        if(lastWaitUs>peakWaitUs)peakWaitUs=lastWaitUs;
    }
};
}
