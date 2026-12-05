from pathlib import Path
import urllib.request,subprocess,hashlib,json,concurrent.futures
root=Path(__file__).resolve().parents[1]; src=root/'source';dest=root/'downloads';dest.mkdir(exist_ok=True)
items=[];section=False
for line in (src/'source.dsc').read_text().splitlines():
 if line=='Checksums-Sha256:':section=True;continue
 if section and not line.startswith(' '):break
 if section:
  h,n,f=line.split();items.append(dict(name=f,sha256=h,size=int(n),url='https://mirrors.ustc.edu.cn/ubuntu/pool/main/l/linux-hwe-6.8/'+f))
for p in ['gcc-12','cpp-12','libgcc-12-dev','gcc-12-base']:
 data=subprocess.check_output(['apt-cache','show',p],text=True).split('\n\n')[0];fields=dict(row.split(': ',1) for row in data.splitlines() if ': ' in row and not row.startswith(' '))
 assert fields['Version']=='12.3.0-1ubuntu1~22.04.3'
 items.append(dict(name=Path(fields['Filename']).name,sha256=fields['SHA256'],size=int(fields['Size']),url='https://mirrors.ustc.edu.cn/ubuntu/'+fields['Filename']))
def get(item):
 path=dest/item['name'];h=hashlib.sha256()
 if path.exists() and path.stat().st_size==item['size']:
  with path.open('rb') as f:
   for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
  if h.hexdigest()==item['sha256']:return item
 h=hashlib.sha256()
 with urllib.request.urlopen(item['url'],timeout=60) as response,path.with_suffix(path.suffix+'.part').open('wb') as out:
  for block in iter(lambda:response.read(1024*1024),b''):out.write(block);h.update(block)
 assert h.hexdigest()==item['sha256'],item['name']
 part=path.with_suffix(path.suffix+'.part');assert part.stat().st_size==item['size'];part.replace(path)
 print('Verified',item['name'],item['size'],flush=True);return item
with concurrent.futures.ThreadPoolExecutor(3) as pool:
 checked=list(pool.map(get,items))
(src/'download_manifest.json').write_text(json.dumps(checked,indent=2)+'\n')
