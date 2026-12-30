#include "wheel_trace.h"
#include <string.h>

static void put_le(uint8_t *out, uint64_t value, unsigned size) {
    for (unsigned i=0;i<size;++i) out[i]=(uint8_t)(value>>(8u*i));
}
void WheelTrace_Record(WheelTrace *trace, const Telemetry *t) {
    const TelemetrySample *s=&t->status;
    if (!s->have || (trace->count && trace->generation==t->generation && trace->sequence==s->sequence)) return;
    if (trace->generation!=t->generation || s->sequence!=trace->sequence+1u) trace->next=trace->count=0;
    trace->generation=t->generation; trace->sequence=s->sequence; trace->latest_us=s->sample_us;
    WheelTraceRow *row=&trace->rows[trace->next];
    row->raw_ms=s->raw_ms;
    row->fields[0]=s->data[4];           // v1 low status flags (includes armed)
    memcpy(row->fields+1,s->data+12,4);  // left and right targets, mm/s
    memcpy(row->fields+5,s->data+38,12); // left and right PWM (per mille) and encoder counts
    trace->next=(trace->next+1u)%WHEEL_TRACE_ROWS;
    if (trace->count<WHEEL_TRACE_ROWS) ++trace->count;
}
size_t WheelTrace_Encode(const WheelTrace *trace, uint64_t now_us, int64_t epoch_ns,
                         char *out, size_t cap) {
    static const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    if (!cap) return 0;
    *out='\0';
    if (!trace->count || epoch_ns<=0 || now_us<trace->latest_us || now_us-trace->latest_us>200000u) return 0;
    const uint32_t last=trace->rows[(trace->next+WHEEL_TRACE_ROWS-1u)%WHEEL_TRACE_ROWS].raw_ms;
    unsigned n=trace->count, first=(trace->next+WHEEL_TRACE_ROWS-n)%WHEEL_TRACE_ROWS;
    while (n>1u && last-trace->rows[first].raw_ms>2000u) {
        --n; first=(first+1u)%WHEEL_TRACE_ROWS;
    }
    const uint32_t raw=trace->rows[first].raw_ms;
    const uint64_t span_us=(uint64_t)(last-raw)*1000u;
    if (trace->latest_us<span_us) return 0;
    const uint64_t base_ns=(uint64_t)epoch_ns+(trace->latest_us-span_us)*1000u;
    uint8_t bytes[20u+19u*WHEEL_TRACE_ROWS];
    put_le(bytes,base_ns,8); put_le(bytes+8,raw,4);
    put_le(bytes+12,trace->sequence-n+1u,4); put_le(bytes+16,trace->generation,4);
    for (unsigned i=0;i<n;++i) {
        const WheelTraceRow *row=&trace->rows[(first+i)%WHEEL_TRACE_ROWS];
        uint8_t *p=bytes+20u+19u*i;
        put_le(p,row->raw_ms-raw,2); memcpy(p+2,row->fields,sizeof(row->fields));
    }
    size_t len=20u+19u*n, text=4u*((len+2u)/3u);
    if (cap<=text) return 0;
    for (size_t i=0,j=0;i<len;i+=3) {
        unsigned x=bytes[i], y=i+1<len?bytes[i+1]:0, z=i+2<len?bytes[i+2]:0;
        out[j++]=alphabet[x>>2]; out[j++]=alphabet[((x&3u)<<4)|(y>>4)];
        out[j++]=i+1<len?alphabet[((y&15u)<<2)|(z>>6)]:'=';
        out[j++]=i+2<len?alphabet[z&63u]:'=';
    }
    out[text]='\0'; return text;
}
