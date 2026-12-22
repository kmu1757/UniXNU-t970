/* Blocking touch queue, adapted from the earlier redwood_input.c (APSL 2.0).
 * Real Goodix and PMIC producers have separate queues and prerequisite gates. */
#include <pexpert/arm64/board_config.h>
#if defined(PONG)
#include <kern/clock.h>
#include <kern/locks.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/pong_input.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

#define QUEUE_SIZE 512
static LCK_GRP_DECLARE(touch_group,"pong-touch");
static LCK_MTX_DECLARE(touch_lock,&touch_group);
static LCK_MTX_DECLARE(node_lock,&touch_group);
struct input_queue {
    struct pong_touch samples[QUEUE_SIZE];
    uint32_t head,tail;
    bool opened,ready;
};
static struct input_queue queues[2];
static int input_major=-1;
/* z154 hangwatch (pong_hangwatch.c): when a finger or button last went down, and the touch samples the UI has not read
 * (bit 31: the queue is open). */
volatile uint64_t pong_touch_last_down;
uint32_t pong_touch_unread(void);
uint32_t
pong_touch_unread(void)
{
    return (queues[0].opened?1u<<31:0u)|((queues[0].tail-queues[0].head)&0x7fffffffu);
}

void
pong_touch_post(uint32_t type,uint32_t finger,uint32_t x,uint32_t y)
{
    if (type<PONG_TOUCH_DOWN || type>PONG_PEN) return;
    if (type==PONG_BUTTON_DOWN || type==PONG_BUTTON_UP) {
        if (finger>=3u) return;
    } else if (type<=PONG_TOUCH_UP) {
        if (finger>=10u) return;
        if (x>65535) x=65535;
        if (y>65535) y=65535;
    }
    struct input_queue *q=&queues[type==PONG_BUTTON_DOWN || type==PONG_BUTTON_UP];
    lck_mtx_lock(&touch_lock);
    if (q->tail-q->head==QUEUE_SIZE) q->head++;
    q->samples[q->tail++%QUEUE_SIZE]=(struct pong_touch){mach_absolute_time(),type,finger,x,y};
    lck_mtx_unlock(&touch_lock);
    if (type==PONG_TOUCH_DOWN || type==PONG_BUTTON_DOWN) pong_touch_last_down=mach_absolute_time();
    wakeup(q);
}

static int
touch_open(dev_t dev,int flags,__unused int kind,__unused struct proc *p)
{
    if (flags&FWRITE) return EACCES;
    if (minor(dev)>1) return ENXIO;
    struct input_queue *q=&queues[minor(dev)];
    lck_mtx_lock(&touch_lock);
    int error=q->opened?EBUSY:0;
    if (!error) {q->opened=true;q->head=q->tail;}
    lck_mtx_unlock(&touch_lock);
    return error;
}

static int
touch_close(dev_t dev,__unused int flags,__unused int kind,__unused struct proc *p)
{
    if (minor(dev)>1) return ENXIO;
    lck_mtx_lock(&touch_lock);queues[minor(dev)].opened=false;lck_mtx_unlock(&touch_lock);return 0;
}

static int
touch_read(dev_t dev,struct uio *uio,int flags)
{
    if (minor(dev)>1) return ENXIO;
    struct input_queue *q=&queues[minor(dev)];
    if (uio_resid(uio)<(user_ssize_t)sizeof(struct pong_touch)) return EINVAL;
    int error=0;
    lck_mtx_lock(&touch_lock);
    while (q->head==q->tail) {
        if (flags&IO_NDELAY) {error=EWOULDBLOCK;break;}
        error=msleep(q,&touch_lock,PZERO|PCATCH,"pong-input",NULL);
        if (error) break;
    }
    if (!error) {
        struct pong_touch sample=q->samples[q->head++%QUEUE_SIZE];
        lck_mtx_unlock(&touch_lock);
        return uiomove((caddr_t)&sample,sizeof(sample),uio);
    }
    lck_mtx_unlock(&touch_lock);return error;
}

static const struct cdevsw touch_cdevsw={
    .d_open=touch_open,.d_close=touch_close,.d_read=touch_read,.d_write=eno_rdwrt,
    .d_ioctl=eno_ioctl,.d_stop=eno_stop,.d_reset=eno_reset,.d_select=eno_select,
    .d_mmap=eno_mmap,.d_strategy=eno_strat,.d_type=0,
};

static bool
input_ready(unsigned kind,const char *name)
{
    bool result=false;
    lck_mtx_lock(&node_lock);
    if (queues[kind].ready) {result=true;goto out;}
    if (input_major<0) input_major=cdevsw_add(-1,&touch_cdevsw);
    if (input_major<0) goto out;
    if (devfs_make_node(makedev(input_major,kind),DEVFS_CHAR,UID_ROOT,GID_WHEEL,0444,"%s",name)) {
        queues[kind].ready=true;result=true;
    }
out:
    lck_mtx_unlock(&node_lock);return result;
}

bool pong_touch_device_ready(void) {return input_ready(0,"pong-touch");}
bool pong_buttons_device_ready(void) {return input_ready(1,"pong-buttons");}
#endif
