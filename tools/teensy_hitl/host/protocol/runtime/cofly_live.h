/* Local station transport. No serial port, flight EEPROM or physical SD writes.
 * Layout shared with ground_station/simulation.py. The station owns bytes
 * 32..107. Publish a request / acknowledgement only after its payload. */
#pragma once
#include <io.h>
#include <fcntl.h>
#include <sys/stat.h>
enum { LIVE_TABLE=4096, LIVE_METADATA=LIVE_TABLE+MAX_NODES*PARAM_LIMIT,
       LIVE_SIZE=LIVE_METADATA+65536,
       LIVE_SAMPLE=256, LIVE_STRIDE=256, LIVE_REQUEST=32,
       /* SIL writes the staging area before its TUNED datagram (sync_store.py).
        * The GCS sees the committed copy only, never a partially updated mask. */
       SYNC_STAGE=2048, SYNC_VISIBLE=3072, SYNC_SIZE=1024, SYNC_ROW=80, SYNC_STRIDE=304 };
static void close_live(Live *l) {
    if (l->view) {
        InterlockedExchange((volatile LONG *)l->view,0);
        UnmapViewOfFile(l->view);
        l->view=NULL;
    }
    if (l->mapping) { CloseHandle(l->mapping); l->mapping=NULL; }
    for (unsigned i=0;i<MAX_NODES;i++) if (l->csv[i]) {
        if (fclose(l->csv[i])) l->io_error=1;
        l->csv[i]=NULL;
    }
}

#ifndef COFLY_PROTOCOL_TEST
static int open_live(Bench *b,const mxArray *spec) {
    Live *l=&b->live;
    if (!mxIsCell(spec) || mxGetNumberOfElements(spec)!=3) return 0;
    const mxArray *path=mxGetCell(spec,1);
    if (!mxIsChar(path) || mxGetNumberOfElements(path)>960) return 0;
    if (b->continuous && !mxIsEmpty(path)) {
        for (unsigned i=0;i<b->count;i++) {
            wchar_t file[1024]={0};
            size_t length=mxGetNumberOfElements(path);
            memcpy(file,mxGetChars(path),length*sizeof(wchar_t));
            swprintf(file+length,1024-length,L"\\%c\\datalog.csv",'A'+i);
            int fd=_wopen(file,_O_WRONLY|_O_CREAT|_O_EXCL|_O_BINARY,_S_IREAD|_S_IWRITE);
            if (fd<0) { mexPrintf("Logger open failed (errno %d)\n",errno); return 0; }
            FILE *f=l->csv[i]=_fdopen(fd,"wb");
            if (!f) { _close(fd); return 0; }
            for (int j=0;j<FlightLogWidth;j++)
                fprintf(f,"%s%s",j?",":"",log_columns[j].name);
            if (fprintf(f,"\r\n")<0) return 0;
        }
    }
    if (!b->param_size[0]) return 1;
    const wchar_t *name=mxGetScalar(mxGetCell(spec,0)) ?
        L"Local\\CoFlyLiveV1_sil" : L"Local\\CoFlyLiveV1_bench";
    l->mapping=CreateFileMappingW(INVALID_HANDLE_VALUE,NULL,PAGE_READWRITE,0,LIVE_SIZE,name);
    if (!l->mapping || GetLastError()==ERROR_ALREADY_EXISTS) return 0;
    l->view=(uint8_t *)MapViewOfFile(l->mapping,FILE_MAP_ALL_ACCESS,0,0,LIVE_SIZE);
    if (!l->view) return 0;
    for (unsigned i=0;i<b->count;i++)
        memcpy(l->view+LIVE_TABLE+i*PARAM_LIMIT,b->param_file[i],b->param_size[i]);
    const mxArray *descriptors=mxGetCell(spec,2);
    if (!mxIsUint8(descriptors) || mxGetNumberOfElements(descriptors)>65536) return 0;
    memcpy(l->view+LIVE_METADATA,mxGetData(descriptors),mxGetNumberOfElements(descriptors));
    write32(l->view+4,b->count);
    if (b->count==3 && mxGetScalar(mxGetCell(spec,0)))
        write32(l->view+SYNC_STAGE,b->session);
    return 1; /* Session ID remains zero until a committed sample. */
}
#endif

static void publish_sample(Bench *b) {
    Live *l=&b->live;
    uint8_t *v=l->view;
    if (v) InterlockedIncrement((volatile LONG *)(v+12));
    for (unsigned i=0;i<b->count;i++) {
        const uint8_t *sample=b->rx[i]+17;
        if (v) {
            uint8_t *dest=v+LIVE_SAMPLE+i*LIVE_STRIDE;
            write32(dest,b->profile_flags[i]);
            memcpy(dest+4,sample,39*4);
            memcpy(dest+160,b->receiver_us+(b->step-b->window_start)*8,16);
        }
        FILE *f=l->csv[i];
        if (!f || l->io_error) continue;
        for (int j=0;j<FlightLogWidth;j++) {
            uint32_t bits=read32(sample+4*j);
            float x;memcpy(&x,&bits,4);
            if (j) fputc(',',f);
            if (log_columns[j].integer) fprintf(f,"%u",(unsigned)bits);
            else fprintf(f,"%.6f",(double)x);
        }
        if (fprintf(f,"\r\n")<0 || ferror(f) || (b->step%500==0 && fflush(f))) l->io_error=1;
    }
    if (v) {
        if (!b->step) memcpy(v+SYNC_VISIBLE,v+SYNC_STAGE,SYNC_SIZE);
        write32(v+8,b->step);
        InterlockedIncrement((volatile LONG *)(v+12));
        InterlockedExchange((volatile LONG *)v,(LONG)b->session);
    }
}

/* COMMIT has one shared packet length for the fleet. Keep legacy sessions
 * unchanged unless every board supports this extension. */
static int usb_exchange(const Bench *b) {
    if (b->step%5!=4 && !b->live.usbAck && b->step!=0) return 0;
    for (unsigned i=0;i<b->count;i++)
        if (!(b->profile_flags[i]&USB_TUNING)) return 0;
    return 1;
}

static unsigned usb_poll_node(Bench *b) {
    if (b->step%5!=4 || (!b->continuous && b->step+1>=b->target)) return 0;
    /* Give a waiting local client the next slot after a USB transaction. */
    Live *l=&b->live;
    if (l->view && read32(l->view+LIVE_REQUEST)!=l->request &&
        l->lastUsbStep && l->lastUsbStep+4==(unsigned)b->step) return 0;
    unsigned node=l->nextUsbNode;
    l->nextUsbNode=(node+1)%b->count;
    return node+1;
}

#ifndef COFLY_PROTOCOL_TEST
static unsigned commit_record(Bench *b,unsigned node,const char *record) {
    Live *l=&b->live;
    uint8_t *v=l->view;
    unsigned status=0;
    mxArray *args[]={mxCreateDoubleScalar(node+1),mxCreateString(record),
                     mxCreateDoubleScalar(b->step),mxCreateLogicalScalar(!!(b->profile_flags[node]&(1u<<25)))};
    mxArray *outputs[2]={NULL,NULL};
    mxArray *err=mexCallMATLABWithTrap(2,outputs,4,args,"coflyCommitParameter");
    mxArray *result=outputs[0];
    for (int k=0;k<4;k++) mxDestroyArray(args[k]);
    if (err || !result || !mxIsUint8(result) || mxGetNumberOfElements(result)>PARAM_LIMIT) {
        status=8; /* Board applied. Station must not claim a successful save. */
        if (err) mxDestroyArray(err);
    } else {
        InterlockedIncrement((volatile LONG *)(v+12));
        write32(v+LIVE_SAMPLE+node*LIVE_STRIDE,b->profile_flags[node]);
        uint8_t *dst=v+LIVE_TABLE+node*PARAM_LIMIT;
        memset(dst,0,PARAM_LIMIT);
        memcpy(dst,mxGetData(result),mxGetNumberOfElements(result));
        InterlockedIncrement((volatile LONG *)(v+12));
        if (!outputs[1] || !mxIsLogicalScalarTrue(outputs[1])) {
            int temporary=!(b->profile_flags[node]&(1u<<25)) ||
                !strncmp(record,"sd_param_save_enabled:",sizeof("sd_param_save_enabled:")-1);
            status=temporary ? 9 : 8;
        }
    }
    if (status==8) write32(v+28,read32(v+28)|(1u<<node));
    if (outputs[1]) mxDestroyArray(outputs[1]);
    if (result) mxDestroyArray(result);
    return status;
}

static unsigned commit_tune(Bench *b) {
    Live *l=&b->live;
    uint8_t *v=l->view;
    const uint8_t *sync=v+SYNC_STAGE;
    if (b->count!=3 || read32(sync)!=b->session || !read32(sync+SYNC_ROW+4))
        return commit_record(b,l->node,l->record);
    if (read32(sync+4)!=(uint32_t)b->step || read32(sync+8)!=l->node+1 || sync[79]) return 8;
    /* A checkbox changes the sender's list, not its value. Mirror only the
     * peers that accepted a new value, respecting each one's own save switch. */
    unsigned status=!strncmp(l->record,"@sync",5) ?
        ((b->profile_flags[l->node]&(1u<<25)) ? 0 : 9) : commit_record(b,l->node,l->record);
    const unsigned peers=read32(sync+SYNC_ROW+l->node*SYNC_STRIDE+12);
    for (unsigned i=0;i<b->count;i++) {
        if (i==l->node || !(peers&(1u<<i))) continue;
        if (commit_record(b,i,(const char *)(sync+16))==8) status=8;
    }
    if (read32(sync+12)) status=8;
    InterlockedIncrement((volatile LONG *)(v+12));
    memcpy(v+SYNC_VISIBLE,sync,SYNC_SIZE);
    InterlockedIncrement((volatile LONG *)(v+12));
    return status;
}
#endif

static void acknowledge(Bench *b,unsigned status) {
    Live *l=&b->live;
    uint8_t *v=l->view;
    if (!v && !status) status=9; /* No linked file: session RAM only. */
#ifndef COFLY_PROTOCOL_TEST
    if (!status) status=commit_tune(b);
#endif
    if (l->usbNode) {
        l->usbAck=l->usbNode;
        l->usbStatus=status;
        l->usbNode=0;
        return;
    }
    if (!v) return;
    write32(v+20,status);
    write32(v+24,b->step);
    InterlockedExchange((volatile LONG *)(v+16),(LONG)l->request);
}

/* Reuse the completed QUIESCE slot for one optional transaction before PREPARE. */
static void poll_live(Bench *b) {
    Live *l=&b->live;
    uint8_t *v=l->view;
    if (b->step==0 || b->step%5 || l->lastTuneStep==(unsigned)b->step) return;
    if (l->usbNode) {
        l->lastUsbStep=l->lastTuneStep=(unsigned)b->step;
        l->node=l->usbNode-1;
        if (v && (read32(v+28)&(1u<<l->node))) {
            acknowledge(b,8);
            return;
        }
        b->plan[START_QUIESCE]=(Round){TUNE,TUNED,(uint8_t)(1u<<l->node),{0},"TUNE"};
        b->phase=START_QUIESCE;
        return;
    }
    if (!v || !read32(v)) return;
    unsigned request=InterlockedCompareExchange((volatile LONG *)(v+LIVE_REQUEST),0,0);
    if (request==l->request || read32(v+24)==(unsigned)b->step) return;
    l->request=request;
    l->lastTuneStep=(unsigned)b->step;
    l->node=read32(v+40);
    memcpy(l->record,v+44,64);
    if (read32(v+36)!=b->session || l->node>=b->count || l->record[63] ||
        !(b->profile_flags[l->node]&VIRTUAL_TUNING) || (read32(v+28)&(1u<<l->node))) {
        acknowledge(b,7);
        return;
    }
    b->plan[START_QUIESCE]=(Round){TUNE,TUNED,(uint8_t)(1u<<l->node),{0},"TUNE"};
    b->phase=START_QUIESCE;
}
