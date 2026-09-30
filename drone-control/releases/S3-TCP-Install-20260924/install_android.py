import subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent
adb=str(ROOT/'adb/adb.exe')
def main():
    r=subprocess.run([adb,'devices','-l'],capture_output=True,text=True,check=True)
    print(r.stdout)
    devices=[line.split()[0] for line in r.stdout.splitlines()[1:] if len(line.split())>=2 and line.split()[1]=='device']
    if not devices:raise RuntimeError('沒有已授權的 Android 裝置；請開啟 USB 偵錯並在手機允許此電腦。')
    for i,serial in enumerate(devices,1):print(f'{i}. {serial}')
    value=input('選擇手機編號（Q 取消）: ').strip()
    if value.upper()=='Q':return
    if not value.isdecimal() or not 1<=int(value)<=len(devices):raise ValueError('編號錯誤')
    serial=devices[int(value)-1]
    if input(f'安裝到 {serial}？輸入 INSTALL 確認: ').strip()!='INSTALL':return
    subprocess.run([adb,'-s',serial,'install','-r',str(ROOT/'android/app-debug.apk')],check=True)
    print('APK 覆蓋安裝完成。')
if __name__=='__main__':
    try:main()
    except (Exception,KeyboardInterrupt) as e:print(e);sys.exit(1)
