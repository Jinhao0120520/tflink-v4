"""Interactive, offline ESP32-S3 flasher. No automatic port selection or full-chip erase."""
import argparse, datetime, hashlib, json, re, subprocess, sys
from pathlib import Path
from serial.tools import list_ports
ROOT=Path(__file__).resolve().parent

def ports():
    return sorted(list(list_ports.comports()),key=lambda p:p.device)
def choose_port(available, value=None):
    known={p.device.upper():p.device for p in available}
    if value is None:
        for i,p in enumerate(available,1): print(f'{i}. {p.device}  {p.description}')
        value=input('輸入編號或 COM 名稱（Q 離開）: ').strip()
    if value.upper()=='Q':return None
    if value.isdecimal():
        i=int(value)-1
        if not 0<=i<len(available):raise ValueError('COM 編號不在清單內')
        return available[i].device
    if value.upper() not in known:raise ValueError('只能選擇清單中存在的 COM 埠')
    return known[value.upper()]
def verified_images():
    manifest=json.loads((ROOT/'firmware/manifest.json').read_text(encoding='utf8'))
    result=[]
    for item in manifest['images']:
        file=(ROOT/'firmware'/item['file']).resolve()
        if ROOT/'firmware' not in file.parents:raise ValueError('Invalid firmware path')
        if hashlib.sha256(file.read_bytes()).hexdigest()!=item['sha256']:raise ValueError(f'韌體校驗失敗: {file.name}')
        result.extend([item['offset'],str(file)])
    return result

def command(port,after='no_reset'):
    return [sys.executable,'-I','-X','utf8','-m','esptool','--chip','esp32s3','--port',port,
            '--baud','460800','--before','default_reset','--after',after]
def run(args,log):
    # Stream output immediately: backup progress must not look like a hang.
    if '-u' not in args: args.insert(1, '-u')
    lines=[]
    with log.open('a',encoding='utf8') as f:
        with subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                text=True,encoding='utf8',errors='replace',bufsize=1) as process:
            for line in process.stdout:
                print(line,end='',flush=True);f.write(line);f.flush();lines.append(line)
            code=process.wait()
    if code:raise RuntimeError('燒錄工具失敗；已停止。請查看日誌，或按住 BOOT 再按 RESET 後重試。')
    return ''.join(lines)

def main(argv=None):
    parser=argparse.ArgumentParser()
    parser.add_argument('--list',action='store_true');parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--port');args=parser.parse_args(argv)
    available=ports()
    if args.list:
        for p in available:print(f'{p.device}\t{p.description}')
        if not available:print('未找到 COM 埠。請使用資料 USB 線連接 S3。')
        return 0
    images=verified_images()
    if args.dry_run:
        print('韌體 SHA-256 校驗通過。預定寫入（尚未接觸裝置）:')
        for i in range(0,len(images),2):print(images[i],Path(images[i+1]).name)
        print('流程: 選擇 COM → 確認 → 檢查 ESP32-S3/Flash 容量 → 完整備份 → 分區寫入及校驗')
        return 0
    if not available:raise RuntimeError('未找到 COM 埠；請接上 S3 後重試。')
    port=choose_port(available,args.port)
    if port is None:return 0
    print(f'目標 {port}。請確認這是 ESP32-S3，不是飛控；關閉佔用序列埠的軟體，拆下螺旋槳。')
    if input(f'輸入 FLASH {port.upper()} 開始，其他輸入取消: ').strip().upper()!=f'FLASH {port.upper()}':
        print('已取消，未開啟序列埠。');return 0
    stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    logs=ROOT/'logs';logs.mkdir(exist_ok=True);log=logs/f'flash-{port}-{stamp}.log'
    info=run(command(port)+['flash_id'],log)
    match=re.search(r'Detected flash size:\s*(\d+)MB',info)
    if not match or int(match.group(1))<8:raise RuntimeError('無法確認 Flash 至少 8MB，停止燒錄。')
    backups=ROOT/'backups';backups.mkdir(exist_ok=True)
    backup=backups/f'{port}-{stamp}-before.bin'
    run(command(port)+['read_flash','0',hex(int(match.group(1))*1024*1024),str(backup)],log)
    expected=int(match.group(1))*1024*1024
    if not backup.exists() or backup.stat().st_size!=expected:raise RuntimeError('備份不完整，停止燒錄。')
    run(command(port,'hard_reset')+['write_flash','--flash_mode','dio','--flash_freq','80m','--flash_size','8MB']+images,log)
    print(f'燒錄與 esptool 寫入校驗成功。備份: {backup}\n日誌: {log}')
    print('S3 重新啟動後，手機連上 DroneControl-S3 Wi-Fi，安裝配套 APK。')
    return 0
if __name__=='__main__':
    try:sys.exit(main())
    except (Exception,KeyboardInterrupt) as e:print(f'\n停止: {e}');sys.exit(1)
