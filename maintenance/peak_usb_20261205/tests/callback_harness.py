"""Extract the actual callback into a userspace mock. Never accesses USB/CAN."""
from pathlib import Path
import json,subprocess,re
ROOT=Path(__file__).resolve().parents[1]
HEAD=r'''
#include <stdio.h>
#include <errno.h>
#include <stdbool.h>
#define PCAN_USB_STATE_STARTED 1
#define GFP_ATOMIC 0
#define HZ 100
struct urb;
struct peak_usb_device;
struct net_device { int present; };
struct adapter { int (*dev_decode_buf)(struct peak_usb_device *,struct urb *);int rx_buffer_size; };
struct peak_usb_device { struct net_device *netdev;struct adapter *adapter;int state;void *udev;int ep_msg_in;int rx_submitted; };
struct urb {void *context;int status;int actual_length;int transfer_buffer_length;void *transfer_buffer;};
static int decoded,filled,anchored,submitted,unanchored,detached,dumps,dump_bytes,errors,rate_left,decode_error,submit_error;
static int netif_device_present(struct net_device *n){return n->present;}
struct ratelimit_state {int left;};
static struct ratelimit_state peak_usb_decode_rs={2};
static int __ratelimit(struct ratelimit_state *r){if(r->left>0){--r->left;return 1;}return 0;}
static int net_ratelimit(void){if(rate_left>0){--rate_left;return 1;}return 0;}
#define netdev_err(...) (++errors)
#define netdev_warn(...) (++errors)
#define netdev_info(...) (++errors)
static int decode(struct peak_usb_device *d,struct urb *u){++decoded;return decode_error;}
static void pcan_dump_mem(const char *p,const void *b,int len){++dumps;dump_bytes+=len;}
static int usb_rcvbulkpipe(void *u,int ep){return 0;}
static void usb_fill_bulk_urb(struct urb*u,void*d,int p,void*b,int n,void(*cb)(struct urb*),void*c){++filled;}
static void usb_anchor_urb(struct urb*u,int*a){++anchored;}
static int usb_submit_urb(struct urb*u,int g){++submitted;return submit_error;}
static void usb_unanchor_urb(struct urb*u){++unanchored;}
static void netif_device_detach(struct net_device*n){++detached;}
'''
TAIL=r'''
int main(void){
 struct net_device n={1};struct adapter a={decode,2048};struct peak_usb_device d={&n,&a,1,0,0,0};struct urb u={&d,0,36,2048,0};
 for(int c=0;c<7;c++){
  decoded=filled=anchored=submitted=unanchored=detached=dumps=dump_bytes=errors=0;rate_left=10;peak_usb_decode_rs.left=2;decode_error=-EINVAL;submit_error=0;u.status=0;u.actual_length=36;n.present=1;d.state=1;
  if(c==1)decode_error=0;
  if(c==2)u.status=-ESHUTDOWN;
  if(c==3)n.present=0;
  if(c==4)d.state=0;
  if(c==5)u.actual_length=0;
  if(c==6)submit_error=-ENODEV;
  int count=c==0?1000:1;for(int k=0;k<count;k++)peak_usb_read_bulk_callback(&u);
  printf("{\"case\":%d,\"decoded\":%d,\"filled\":%d,\"anchored\":%d,\"submitted\":%d,\"unanchored\":%d,\"detached\":%d,\"dumps\":%d,\"dump_bytes\":%d}\n",c,decoded,filled,anchored,submitted,unanchored,detached,dumps,dump_bytes);
 }
}
'''
def callback(source):
 start=source.index('static void peak_usb_read_bulk_callback(struct urb *urb)'); pos=source.index('{',start);depth=0
 for i in range(pos,len(source)):
  if source[i]=='{':depth+=1
  elif source[i]=='}':
   depth-=1
   if depth==0:return source[start:i+1]
 raise ValueError('No complete callback')
results={}
for variant in ('baseline','patched'):
 code=HEAD+callback((ROOT/'build'/variant/'pcan_usb_core.c').read_text())+TAIL
 c=ROOT/'tests'/(variant+'_mock.c');c.write_text(code);exe=c.with_suffix('')
 subprocess.run(['gcc','-O2','-std=c11',str(c),'-o',str(exe)],check=True)
 results[variant]=[json.loads(row) for row in subprocess.check_output([str(exe)],text=True).splitlines()]
for before,after in zip(results['baseline'],results['patched']):
 for key in ('case','decoded','filled','anchored','submitted','unanchored','detached'):assert before[key]==after[key],(key,before,after)
assert results['baseline'][0]['dumps']==1000
assert results['patched'][0]['dumps']==2
assert results['patched'][0]['dump_bytes']==72
assert results['baseline'][0]['dump_bytes']==2048000
report=dict(passed=True,source_extracted=True,hardware_access=False,limiter_mocked=True,results=results)
(ROOT/'artifacts/callback_harness.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({'passed':True,'cases':7,'baseline_dumps':1000,'patched_dumps':2,'hardware_access':False}))
