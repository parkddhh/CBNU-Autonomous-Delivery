"""Usage: python3 record.py PROBE OUTPUT_DIR [SECONDS]"""
import pathlib, subprocess, sys, time, psutil, csv

out = pathlib.Path(sys.argv[2])
out.mkdir(parents=True)
gpu = 'utilization.gpu,memory.used,memory.total,temperature.gpu,driver_version'
psutil.cpu_percent(percpu=True)
processes = list(psutil.process_iter())
for proc in processes:
    try:
        proc.cpu_percent()
    except psutil.Error:
        pass
with (out/'frames.csv').open('w') as frames, (out/'resources.csv').open('w') as resources:
    w = csv.writer(resources)
    w.writerow('mono,cpu,max_core,ram_used,ram_available,swap,probe_cpu,top,top_cpu,gpu,vram,total,temp,driver'.split(','))
    with subprocess.Popen([sys.argv[1], *sys.argv[3:]], stdout=frames) as p:
        probe = psutil.Process(p.pid)
        probe.cpu_percent()
        while p.poll() is None:
            time.sleep(1)
            cores = psutil.cpu_percent(percpu=True)
            mem = psutil.virtual_memory()
            top = []
            for proc in processes:
                try:
                    top.append((proc.cpu_percent(), proc.name()))
                except psutil.Error:
                    pass
            usage, name = max(top)
            g = subprocess.check_output(['nvidia-smi','-i','0','--query-gpu='+gpu,
                                         '--format=csv,noheader,nounits'], text=True)
            w.writerow([time.monotonic_ns(),sum(cores)/len(cores),max(cores),mem.used,
                        mem.available,psutil.swap_memory().used,probe.cpu_percent(),
                        name,usage,*g.strip().split(', ')])
        sys.exit(p.returncode)
