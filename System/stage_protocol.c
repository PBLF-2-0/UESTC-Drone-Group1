#include "stage_link.h"
#include "telemetry.h"

static const char *const names[] = {"","CAP","GET","MAP","CFG","FLOW","TAKE","GAINS","START","MODE","STOP","PING","TRACE","OFFSET","TUNE","PERF","CAL","ANCHOR","YRATE","WIND","TRIM","STORE","MOTOR","PERI","FREC","PAR","PARS","FUSE","STEPT","FINJ","ACAL","MCAL"};
static uint8_t crc8(const char *s, unsigned n)
{
    uint8_t c=0;
    while (n--) {
        c ^= (uint8_t)*s++;
        for (unsigned k=0;k<8;k++) c=(uint8_t)((c<<1) ^ ((c&128u)?7u:0u));
    }
    return c;
}
static int hexval(char ch)
{
    if (ch >= '0' && ch <= '9') return ch-'0';
    if (ch >= 'A' && ch <= 'F') return ch-'A'+10;
    return -1;
}
static bool read_integer(const char **ptr, const char *end, int32_t *value)
{
    const char *p=*ptr;
    bool negative = p<end && *p=='-';
    if (negative) ++p;
    if (p==end || *p<'0' || *p>'9') return false;
    int32_t number=0;
    do {
        if (number>214748364 || (number==214748364 && *p>'7')) return false;
        number=number*10+(*p++-'0');
    } while (p<end && *p>='0' && *p<='9');
    *value=negative?-number:number;
    *ptr=p;
    return true;
}
static bool parse(const char *s, unsigned n, struct stage_request *out)
{
    if (n<11 || s[1]!='2' || s[2]!='6' || s[3]!=',' || s[n-3]!='*') return false;
    const int hi=hexval(s[n-2]), lo=hexval(s[n-1]);
    if (hi<0 || lo<0 || crc8(s,n-3)!=(unsigned)(hi*16+lo)) return false;
    const char *p=s+4, *end=s+n-3;
    int32_t id;
    if (!read_integer(&p,end,&id) || id<0 || id>65535 || p>=end || *p++!=',') return false;
    const char *start=p;
    while (p<end && *p!=',') ++p;
    unsigned op;
    const unsigned name_count=sizeof names / sizeof names[0];
    for (op=1;op<name_count;op++) {
        const char *a=start,*b=names[op];
        while (a<p && *b && *a==*b) { a++; b++; }
        if (a==p && !*b) break;
    }
    if (op==name_count) return false;
    struct stage_request req={.seq=(uint16_t)id,.op=(uint8_t)op};
    while (p<end) {
        if (*p++!=',' || req.n>=STAGE_ARGS_MAX || !read_integer(&p,end,&req.arg[req.n])) return false;
        ++req.n;
    }
    *out=req;
    return true;
}

bool stage_read(struct stage_reader *r, uint8_t byte, uint32_t now, struct stage_request *out)
{
    if (now-r->last_ms>50u) r->size=0;
    if (byte=='@') { r->line[0]='@'; r->size=1; r->last_ms=now; return false; }
    if (!r->size) return false;
    r->last_ms=now;
    if (byte=='\n') {
        const unsigned n=r->size;
        r->size=0;
        return parse(r->line,n,out);
    }
    if (byte=='\r') return false;
    if (byte<32 || byte>126 || r->size>=sizeof r->line) { r->size=0; return false; }
    r->line[r->size++]=(char)byte;
    return false;
}

unsigned stage_format(const struct stage_request *req,unsigned status,const int32_t *payload,unsigned n,char *reply)
{
    static const char hex[]="0123456789ABCDEF";
    struct text_buffer b={reply,STAGE_REPLY_MAX,0};
    text_append(&b,"!26,"); text_u32(&b,req->seq); text_append(&b,",");
    text_append(&b,names[req->op]); text_append(&b,","); text_u32(&b,status);
    for (unsigned i=0;i<n;i++) { text_append(&b,","); text_i32(&b,payload[i]); }
    const uint8_t c=crc8(reply,b.length);
    if (b.length+5>=b.capacity) return 0;
    reply[b.length++]='*'; reply[b.length++]=hex[c>>4]; reply[b.length++]=hex[c&15];
    reply[b.length++]='\n'; reply[b.length]=0;
    return (unsigned)b.length;
}
