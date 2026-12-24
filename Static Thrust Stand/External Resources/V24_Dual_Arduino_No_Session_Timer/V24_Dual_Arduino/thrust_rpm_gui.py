import csv, math, os, time, queue, threading, json
from auto_thrust import ThrustController, feedback_fault
from pathlib import Path
from datetime import datetime
from collections import deque
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import serial
from serial.tools import list_ports
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

FIELDS={
'nano':['timestamp','elapsed_s','nano_ms','raw','thrust_g','thrust_kg','thrust_N','rpm','ppr','valid'],
'mega':['timestamp','elapsed_s','mega_ms','motor_state','requested_pwm_us','applied_pwm_us','frequency_hz'],
'combined':['timestamp','elapsed_s','nano_ms','raw','thrust_g','thrust_kg','thrust_N','rpm','ppr','valid','mega_ms','motor_state','requested_pwm_us','applied_pwm_us','frequency_hz','nano_age_ms','mega_age_ms','pair_gap_ms','nano_fresh','mega_fresh','nano_connected','mega_connected'],
'auto':['timestamp','elapsed_s','target_g','measured_g','filtered_g','error_g','requested_pwm_us','applied_pwm_us','soft_limit_g','hard_limit_g','max_pwm_us','action'],
'events':['timestamp','elapsed_s','device','direction','message']}
FIELDS['combined'] += ['control_mode','target_g','error_g','soft_limit_g','hard_limit_g','max_pwm_us']
def stamp():return datetime.now().astimezone().isoformat(timespec='milliseconds')
class Link:
 def __init__(self,name,port,q):
  self.name=name; self.q=q; self.stop=threading.Event(); self.lock=threading.Lock(); self.ser=serial.Serial(port,115200,timeout=.1,write_timeout=.2); self.port=port
  threading.Thread(target=self.read,daemon=True).start()
 def read(self):
  buf=bytearray()
  try:
   while not self.stop.is_set():
    data=self.ser.read(self.ser.in_waiting or 1)
    if not data:continue
    buf.extend(data)
    while b'\n' in buf:
     line,_,rest=buf.partition(b'\n');buf=bytearray(rest)
     self.q.put((self,self.name,line.decode('ascii','replace').strip(),time.monotonic(),stamp()))
    if len(buf)>2048:buf.clear()
  except Exception as e:
   if not self.stop.is_set():self.q.put((self,self.name,'LINK_ERROR,'+str(e),time.monotonic(),stamp()))
 def send(self,s):
  with self.lock:
   self.ser.write((s+'\n').encode('ascii'))
   self.ser.flush()
 def close(self):
  self.stop.set();self.ser.close()
class App:
 def __init__(self,r):
  self.r=r;r.title('V24 | Dual Arduino Thrust & RPM Test Stand');r.geometry('1180x780');r.minsize(850,600)
  self.q=queue.Queue();self.links={};self.verified=set();self.latest={};self.files={};self.t0=time.monotonic();self.last_hb=0;self.last_join=0;self.last_plot=0;self.last_id=0;self.link_start={};self.raw_rx={};self.rx_count={};self.last_probe_error='';self.requested=1000;self.stop_pending=False;self.tare_ok=False;self.folder=Path(__file__).resolve().parent/'logs';self.session=None
  self.vars={k:tk.StringVar(value='—') for k in ['nano','mega','thrust','rpm','pwm','state','freq','cal','ppr','rate','raw','log','event','serial_diag']};self.vars['nano'].set('Disconnected');self.vars['mega'].set('Disconnected');self.vars['state'].set('UNKNOWN');self.vars['log'].set('Logging off')
  self.auto=None;self.auto_last_sample=None;self.auto_status=tk.StringVar(value='OFF');self.auto_target=tk.StringVar(value='—');self.auto_error=tk.StringVar(value='—');self.auto_pwm=tk.StringVar(value='—');self.auto_actual=tk.StringVar(value='—');self.auto_elapsed=tk.StringVar(value='—');self.auto_arm_status=tk.StringVar(value='DISARMED / NOT VERIFIED');self.auto_freq_status=tk.StringVar(value='—')
  self.hist={k:deque(maxlen=600) for k in ('nt','g','rpm','mt','pwm')}
  top=ttk.Frame(r,padding=8);top.pack(fill='x');self.ports={}
  for i,k in enumerate(('nano','mega')):
   ttk.Label(top,text=k.upper()).grid(row=i,column=0,sticky='w');c=ttk.Combobox(top,state='readonly',width=14);c.grid(row=i,column=1,padx=6);self.ports[k]=c
   ttk.Button(top,text='Connect / Disconnect',command=lambda k=k:self.toggle(k)).grid(row=i,column=2);ttk.Label(top,textvariable=self.vars[k]).grid(row=i,column=3,sticky='w',padx=8)
  ttk.Button(top,text='Refresh COM',command=self.refresh).grid(row=0,column=4,padx=8)
  tk.Button(top,text='STOP + DISARM',bg='#a61919',fg='white',font=('Segoe UI',13,'bold'),command=self.stop_motor).grid(row=0,column=5,rowspan=2,sticky='nsew',padx=12)
  ttk.Label(r,text='Software STOP is not an E-stop. Keep a physical ESC power cutoff accessible.',foreground='firebrick').pack(anchor='w',padx=10)
  nb=ttk.Notebook(r);nb.pack(fill='both',expand=True,padx=8,pady=8)
  live,cfg,motor,auto,logs=[ttk.Frame(nb,padding=10) for i in range(5)]
  for t,n in zip((live,cfg,motor,auto,logs),('Live measurements','Calibration / Settings','ESC Motor Control','Automatic thrust','Data Logging')):nb.add(t,text=n)
  cards=ttk.Frame(live);cards.pack(fill='x')
  for i,(k,title) in enumerate([('thrust','Thrust (g)'),('rpm','RPM'),('pwm','Applied PWM (µs)'),('state','Mega state')]):
   f=ttk.LabelFrame(cards,text=title,padding=8);f.grid(row=0,column=i,sticky='ew',padx=4);cards.columnconfigure(i,weight=1);ttk.Label(f,textvariable=self.vars[k],font=('Segoe UI',17,'bold')).pack()
  fig=Figure(figsize=(8,5),dpi=100);self.axes=[];self.curves=[]
  for i,(x,y) in enumerate([('Time (s)','Thrust (g)'),('Time (s)','RPM'),('Time (s)','PWM (µs)'),('RPM','Thrust (g)')]):
   ax=fig.add_subplot(2,2,i+1);ax.set_xlabel(x);ax.set_ylabel(y);ax.grid(alpha=.25);line,=ax.plot([],[],'.-' if i==3 else '-');self.axes.append(ax);self.curves.append(line)
  fig.tight_layout();self.canvas=FigureCanvasTkAgg(fig,master=live);self.canvas.get_tk_widget().pack(fill='both',expand=True)
  ttk.Button(live,text='Clear plots',command=lambda:[v.clear() for v in self.hist.values()]).pack(anchor='w')
  ttk.Label(cfg,text='Motor power isolated for calibration. Unload → TARE → known mass → CALIBRATE.').pack(anchor='w',pady=5)
  self.entry(cfg,'Known mass (g)','mass','100');ttk.Button(cfg,text='TARE / ZERO',command=lambda:self.calcmd('TARE')).pack(anchor='w',pady=4);ttk.Button(cfg,text='CALIBRATE',command=self.calibrate).pack(anchor='w',pady=4)
  self.entry(cfg,'Pulses per revolution','ppr_entry','1');ttk.Button(cfg,text='Save PPR',command=lambda:self.setting('PPR',self.ppr_entry.get(),1,1000)).pack(anchor='w',pady=4)
  row=ttk.Frame(cfg);row.pack(anchor='w',pady=5);ttk.Label(row,text='Nano reporting rate (Hz)').pack(side='left');self.rate=ttk.Combobox(row,values=[1,2,5,10,20],state='readonly',width=8);self.rate.set('10');self.rate.pack(side='left',padx=8);ttk.Button(row,text='Apply',command=lambda:self.calcmd('RATE,'+self.rate.get())).pack(side='left')
  for k,label in [('cal','Calibration factor'),('ppr','Stored PPR'),('rate','Reporting rate'),('raw','Raw HX711')]:
   row=ttk.Frame(cfg);row.pack(anchor='w',pady=5);ttk.Label(row,text=label+': ').pack(side='left');ttk.Label(row,textvariable=self.vars[k]).pack(side='left')
  ttk.Button(cfg,text='Read settings',command=lambda:[self.send('nano',s) for s in ('GETCAL','GETPPR','GETRATE')]).pack(anchor='w')
  ttk.Label(motor,text='Mega D11 / Timer1 — conventional PWM only. Remove propeller for testing.').pack(anchor='w',pady=8)
  self.entry(motor,'ESC frequency (50–490 Hz)','frequency','50');ttk.Button(motor,text='Apply frequency (disarmed)',command=self.setfreq).pack(anchor='w',pady=6)
  ttk.Button(motor,text='REINITIALIZE PWM (1000 µs, disarmed)',command=self.reinit).pack(anchor='w',pady=4)
  row=ttk.Frame(motor);row.pack(anchor='w',pady=8);ttk.Button(row,text='ARM (5 s)',command=lambda:self.arm('ARM')).pack(side='left');ttk.Button(row,text='ESC ARM SIGNAL (10 s)',command=lambda:self.arm('ESCARM')).pack(side='left',padx=8)
  self.entry(motor,'Manual PWM (1000–1600 µs)','manual','1000');ttk.Button(motor,text='START / APPLY PWM',command=self.run).pack(anchor='w',pady=7)
  ttk.Label(motor,text='Automatic target thrust: open the Automatic thrust tab (experimental).').pack(anchor='w',pady=8)
  for k in ('state','pwm','freq','event','serial_diag'):ttk.Label(motor,textvariable=self.vars[k],wraplength=750).pack(anchor='w',pady=4)
  ttk.Button(motor,text='Retry Mega ID',command=self.retry_id).pack(anchor='w')
  ttk.Label(auto,text='V24 — Continuous target thrust control. Manual arm, automatic PWM adjustment, and recording. Test with motor secured and physical power cutoff.',foreground='firebrick',wraplength=1000).pack(anchor='w',pady=5)
  armrow=ttk.LabelFrame(auto,text='ESC arming and live status',padding=8);armrow.pack(fill='x',pady=5)
  row=ttk.Frame(armrow);row.pack(anchor='w',pady=3)
  ttk.Button(row,text='ARM ESC (5 s)',command=lambda:self.arm('ARM')).pack(side='left',padx=3)
  ttk.Button(row,text='ESC ARM SIGNAL (10 s)',command=lambda:self.arm('ESCARM')).pack(side='left',padx=3)
  ttk.Button(row,text='REINITIALIZE PWM',command=self.reinit).pack(side='left',padx=3)
  ttk.Button(row,text='Apply frequency (disarmed)',command=self.set_auto_freq).pack(side='left',padx=3)
  row=ttk.Frame(armrow);row.pack(anchor='w',pady=3)
  ttk.Label(row,text='ESC frequency (Hz)').pack(side='left')
  self.auto_frequency=ttk.Entry(row,width=9);self.auto_frequency.insert(0,'50');self.auto_frequency.pack(side='left',padx=5)
  for label,var in [('ESC state',self.auto_arm_status),('Applied PWM',self.vars['pwm']),('Frequency',self.vars['freq'])]:
   ttk.Label(row,text=label+':').pack(side='left',padx=(12,2));ttk.Label(row,textvariable=var).pack(side='left')
  settings=ttk.LabelFrame(auto,text='Four test parameters',padding=8);settings.pack(fill='x',pady=7)
  fields=[('Target thrust (g)','target_entry','500'),('Maximum PWM (µs)','max_pwm_entry','1600'),('Maximum PWM step (µs)','step_entry','50'),('PWM update interval (ms)','interval_ms_entry','100')]
  for i,(label,attr,default) in enumerate(fields):
   row=i//2;col=2*(i%2)
   ttk.Label(settings,text=label).grid(row=row,column=col,sticky='w',pady=5)
   e=ttk.Entry(settings,width=12);e.insert(0,default);e.grid(row=row,column=col+1,padx=(5,35));setattr(self,attr,e)
  # Persistent, operator-editable emergency threshold; never invent a default.
  limitbox=ttk.LabelFrame(auto,text='Emergency thrust trip (one-time setup, saved on this PC)',padding=8)
  limitbox.pack(fill='x',pady=6)
  row=ttk.Frame(limitbox);row.pack(anchor='w')
  ttk.Label(row,text='Verified stand emergency thrust (g)').pack(side='left')
  self.limit_entry=ttk.Entry(row,width=12);self.limit_entry.pack(side='left',padx=8)
  ttk.Button(row,text='SAVE LIMIT',command=self.save_emergency_limit).pack(side='left',padx=5)
  self.limit_status=tk.StringVar(value='No validated limit saved — automatic motor control locked')
  ttk.Label(limitbox,textvariable=self.limit_status,wraplength=900).pack(anchor='w',pady=(5,0))
  ttk.Label(limitbox,text='Enter a separately verified rig capacity. Saving persists across GUI restarts; changing the field without saving cannot change the active trip.',wraplength=900).pack(anchor='w',pady=(2,0))
  self.load_emergency_limit_ui()
  actionrow=ttk.Frame(auto);actionrow.pack(anchor='w',pady=6)
  ttk.Button(actionrow,text='START AUTO',command=self.start_auto).pack(side='left',padx=3)
  ttk.Button(actionrow,text='APPLY TARGET LIVE',command=self.change_target).pack(side='left',padx=3)
  tk.Button(actionrow,text='STOP MOTOR + DISARM',bg='#a61919',fg='white',command=self.stop_motor).pack(side='left',padx=8)
  logrow=ttk.Frame(auto);logrow.pack(anchor='w',pady=5)
  ttk.Button(logrow,text='START ALL LOGGING',command=lambda:self.start_logs(['nano','mega','combined','auto'])).pack(side='left',padx=3)
  ttk.Button(logrow,text='STOP LOGGING',command=lambda:self.stop_logs(['nano','mega','combined'])).pack(side='left',padx=3)
  ttk.Label(logrow,textvariable=self.vars['log'],wraplength=540).pack(side='left',padx=8)
  metrics=ttk.LabelFrame(auto,text='Live automatic test status',padding=8);metrics.pack(fill='x',pady=4)
  for i,(label,var) in enumerate([('Control status',self.auto_status),('Target (g)',self.auto_target),('Actual thrust (g)',self.auto_actual),('RPM',self.vars['rpm']),('Error (g)',self.auto_error),('Requested PWM (µs)',self.auto_pwm),('Applied PWM (µs)',self.vars['pwm']),('Test elapsed (s)',self.auto_elapsed)]):
   rr=i//2;col=2*(i%2);ttk.Label(metrics,text=label+': ').grid(row=rr,column=col,sticky='w',pady=3);ttk.Label(metrics,textvariable=var,wraplength=320).grid(row=rr,column=col+1,sticky='w',padx=(0,22))
  ttk.Label(auto,text='Target can change without stopping the motor. At maximum PWM, output is clamped and continues. Ordinary overshoot reduces PWM; it does not disarm. An independently configured emergency overload limit, communication loss or STOP still stops. No fixed session duration: the test continues until STOP or a genuine fault.',wraplength=980).pack(anchor='w',pady=6)
  self.checks={};self.loglabels={}
  for k,title in [('combined','Combined Nano + Mega'),('nano','Individual Nano'),('mega','Individual Mega')]:
   row=ttk.Frame(logs);row.pack(fill='x',pady=6);v=tk.BooleanVar(value=True);self.checks[k]=v;ttk.Checkbutton(row,text=title,variable=v).pack(side='left');ttk.Button(row,text='Start',command=lambda k=k:self.start_logs([k])).pack(side='left',padx=6);ttk.Button(row,text='Stop',command=lambda k=k:self.stop_logs([k])).pack(side='left');label=tk.StringVar(value='OFF');self.loglabels[k]=label;ttk.Label(row,textvariable=label).pack(side='left',padx=8)
  row=ttk.Frame(logs);row.pack(anchor='w',pady=8);ttk.Label(row,text='Combined logger Hz').pack(side='left');self.join_rate=ttk.Combobox(row,values=[1,2,5,10,20],state='readonly',width=8);self.join_rate.set('10');self.join_rate.pack(side='left',padx=8)
  row=ttk.Frame(logs);row.pack(anchor='w',pady=7);ttk.Button(row,text='Start selected logs',command=lambda:self.start_logs([k for k,v in self.checks.items() if v.get()])).pack(side='left');ttk.Button(row,text='Stop all logs',command=lambda:self.stop_logs(list(self.files))).pack(side='left',padx=8);ttk.Button(row,text='Select folder',command=self.choose_folder).pack(side='left');ttk.Button(row,text='Open log folder',command=self.open_folder).pack(side='left',padx=8)
  ttk.Label(logs,textvariable=self.vars['log'],wraplength=900).pack(anchor='w',pady=8);ttk.Label(logs,text='Combined rows are PC-time aligned latest samples; ages and pair gaps are recorded. Blank means missing/stale. Individual files record each received sample.').pack(anchor='w')
  self.diag_path=self.folder/'serial_diagnostics.csv'
  self.refresh();r.protocol('WM_DELETE_WINDOW',self.close);r.after(20,self.tick)
 def entry(self,parent,label,attr,default):
  f=ttk.Frame(parent);f.pack(anchor='w',pady=5);ttk.Label(f,text=label,width=34).pack(side='left');e=ttk.Entry(f,width=12);e.insert(0,default);e.pack(side='left');setattr(self,attr,e)
 def refresh(self):
  values=[p.device for p in list_ports.comports()]
  for c in self.ports.values():c['values']=values
 def toggle(self,k):
  if k in self.links:self.disconnect(k);return
  port=self.ports[k].get()
  if not port or port in [l.port for l in self.links.values()]:messagebox.showerror('COM port','Select a distinct COM port.');return
  try:self.links[k]=Link(k,port,self.q);self.vars[k].set('Connected, verifying '+port);self.latest.pop(k,None);self.verified.discard(k);self.link_start[k]=time.monotonic();self.raw_rx[k]='';self.rx_count[k]=0
  except Exception as e:messagebox.showerror('Connection',str(e))
 def diag(self,k,d,s):
  try:
   self.diag_path.parent.mkdir(parents=True,exist_ok=True)
   new=not self.diag_path.exists()
   with self.diag_path.open('a',newline='',encoding='utf-8') as f:
    w=csv.writer(f)
    if new:w.writerow(['timestamp','device','direction','message'])
    w.writerow([stamp(),k,d,s])
  except OSError:pass
 def retry_id(self):
  if 'mega' not in self.links:return
  if 'mega' in self.verified:
   self.stop_motor()
   self.verified.discard('mega');self.latest.pop('mega',None)
  self.last_id=0;self.link_start['mega']=time.monotonic()-2
 def disconnect(self,k):
  if k=='mega' or self.auto is not None:self.stop_motor()
  l=self.links.pop(k,None);self.verified.discard(k);self.latest.pop(k,None)
  if l:l.close()
  self.vars[k].set('Disconnected')
  if k=='mega':self.vars['state'].set('UNKNOWN');self.auto_arm_status.set('DISCONNECTED');self.vars['pwm'].set('—')
  else:self.tare_ok=False;self.vars['thrust'].set('—');self.vars['rpm'].set('—')
 def send(self,k,s,quiet=False):
  if k not in self.verified or k not in self.links:return False
  try:
   self.links[k].send(s)
   if not quiet:self.event(k,'TX',s)
   return True
  except Exception as e:self.event(k,'ERROR',str(e));self.verified.discard(k);self.vars[k].set('Write failed');return False
 def stop_motor(self):
  if self.auto is not None:
   self.auto=None;self.auto_status.set('STOPPED');self.auto_elapsed.set('—');self.stop_logs(['auto'])
  self.stop_pending=True;self.requested=1000;sent=self.send('mega','STOP');self.vars['event'].set('STOP requested; verify physical motor.' if sent else 'STOP not delivered / link unverified: use physical cutoff.')
 def safe_settings(self):
  if 'mega' in self.links:
   m=self.latest.get('mega');return m and time.monotonic()-m[0]<.5 and m[1]['motor_state']=='DISARMED'
  return True
 def calcmd(self,s):
  if not self.safe_settings():messagebox.showwarning('Settings','Disarm Mega and verify it stopped first.');return
  if s=='TARE' or s.startswith('CALG,'):self.latest.pop('nano',None)
  if s=='TARE':self.tare_ok=False
  self.send('nano',s)
 def calibrate(self):
  try:
   v=float(self.mass.get());assert math.isfinite(v) and 0<v<=1000000 and self.tare_ok
  except Exception:messagebox.showwarning('Calibration','Complete TARE and enter a valid known mass in grams.');return
  self.calcmd('CALG,'+str(v))
 def setting(self,name,s,lo,hi):
  try:v=int(s);assert lo<=v<=hi
  except Exception:messagebox.showerror('Value',f'Enter integer {lo}–{hi}');return
  self.calcmd(f'{name},{v}')
 def setfreq(self):
  try:v=int(self.auto_frequency.get() if getattr(self,'auto_frequency',None) is not None and self.r.focus_get() is self.auto_frequency else self.frequency.get());assert 50<=v<=490
  except Exception:messagebox.showerror('Frequency','Enter 50–490 Hz');return
  self.send('mega',f'FREQ,{v}')
 def set_auto_freq(self):
  try:v=int(self.auto_frequency.get());assert 50<=v<=490
  except Exception:messagebox.showerror('Frequency','Enter 50–490 Hz');return
  if not self.safe_settings():messagebox.showwarning('Frequency','Disarm Mega before changing frequency.');return
  self.send('mega',f'FREQ,{v}')
 def reinit(self):
  if not self.safe_settings() or 'mega' not in self.verified:messagebox.showwarning('PWM','Connect Mega and confirm DISARMED.');return
  self.send('mega','REINIT')
 def arm(self,s):
  if 'mega' not in self.verified or not self.safe_settings():messagebox.showwarning('ARM','Connect Mega and confirm DISARMED.');return
  if messagebox.askyesno('ARM','Propeller removed, motor secured, supported PWM protocol and physical power cutoff ready?'):
   self.stop_pending=False;self.send('mega','HB',True);self.send('mega',s)
 def run(self):
  if self.auto is not None:self.stop_motor();return
  try:v=int(self.manual.get());assert 1000<=v<=1600
  except Exception:messagebox.showerror('PWM','Enter 1000–1600 µs');return
  m=self.latest.get('mega')
  if self.stop_pending or not m or time.monotonic()-m[0]>.5 or m[1]['motor_state'] not in ('ARMED_IDLE','MANUAL'):messagebox.showwarning('PWM','ARM and confirm ready first.');return
  if self.send('mega',f'RUNPWM,{v}'):self.requested=v
 def feedback_issue(self,now):
  n=self.latest.get('nano');m=self.latest.get('mega')
  if 'nano' not in self.verified:return 'Nano communication lost'
  if 'mega' not in self.verified:return 'Mega communication lost'
  if not n or now-n[0]>.6:return 'Nano thrust feedback missing/stale'
  if not m or now-m[0]>.5:return 'Mega PWM report missing/stale'
  if not n[1].get('valid'):return 'Invalid or uncalibrated Nano feedback'
  if self.stop_pending:return 'Motor stop requested'
  if m[1]['motor_state'] not in ('ARMED_IDLE','MANUAL'):return 'Mega not armed: '+m[1]['motor_state']
  return None
 def auto_feedback(self,now):
  n=self.latest.get('nano');m=self.latest.get('mega')
  if not {'nano','mega'}<=self.verified or not n or not m or now-n[0]>.6 or now-m[0]>.5:return None
  if not n[1].get('valid') or m[1]['motor_state'] not in ('ARMED_IDLE','MANUAL') or self.stop_pending:return None
  return n,m
 def safety_config_path(self):
  return Path(__file__).resolve().parent/'SAFETY_SETUP.json'
 def stored_emergency_limit(self):
  try:
   data=json.loads(self.safety_config_path().read_text(encoding='utf-8'))
   value=data.get('max_verified_thrust_g')
   if value is None:return None
   value=float(value)
   if not math.isfinite(value) or value<=0:raise ValueError('Stored emergency threshold is invalid.')
   return value
  except FileNotFoundError:return None
  except (OSError,ValueError,TypeError,json.JSONDecodeError) as e:
   raise ValueError(f'Cannot read saved emergency limit: {e}') from e
 def load_emergency_limit_ui(self):
  try:
   value=self.stored_emergency_limit()
   if value is not None:
    self.limit_entry.delete(0,'end');self.limit_entry.insert(0,f'{value:g}')
    self.limit_status.set(f'SAVED: {value:g} g emergency trip (persists on this laptop)')
  except ValueError as e:self.limit_status.set(str(e))
 def save_emergency_limit(self):
  if self.auto is not None:
   messagebox.showwarning('Emergency limit','Stop the automatic test before changing its emergency threshold.')
   return
  try:
   value=float(self.limit_entry.get())
   if not math.isfinite(value) or value<=0:raise ValueError('Enter a positive, independently verified thrust capacity in grams.')
   # Save only explicit, validated operator input, never a guessed default.
   if not messagebox.askyesno('Confirm verified rig limit',
       f'Confirm {value:g} g is an independently verified emergency thrust threshold for the complete assembled test stand.\n\n'
       'This threshold causes STOP + DISARM, not normal PWM reduction. Save it for future sessions?'):
    return
   path=self.safety_config_path()
   existing={}
   if path.exists():
    existing=json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(existing,dict):raise ValueError('Invalid safety configuration structure.')
   existing['max_verified_thrust_g']=value
   tmp=path.with_suffix('.json.tmp')
   tmp.write_text(json.dumps(existing,indent=2)+'\n',encoding='utf-8')
   tmp.replace(path)
   self.limit_status.set(f'SAVED: {value:g} g emergency trip (persists on this laptop)')
   self.event('system','SAFETY_LIMIT_SAVE',f'Verified emergency trip set to {value:g} g')
  except (OSError,ValueError,TypeError,json.JSONDecodeError) as e:
   messagebox.showerror('Save emergency threshold',str(e))
 def emergency_limit(self):
  value=self.stored_emergency_limit()
  if value is None:raise ValueError('No saved emergency thrust limit. Enter the independently verified stand limit on the Automatic thrust tab and press SAVE LIMIT once.')
  try: typed=float(self.limit_entry.get())
  except (TypeError,ValueError):raise ValueError('Emergency thrust field is invalid; enter a value and press SAVE LIMIT.')
  if not math.isfinite(typed) or not math.isclose(typed,value,rel_tol=0,abs_tol=1e-8):
   raise ValueError('Emergency thrust field has unsaved changes. Press SAVE LIMIT before START AUTO.')
  return value
 def start_auto(self):
  if self.auto is not None:return
  try:
   limit=self.emergency_limit()
   ctl=ThrustController(float(self.target_entry.get()),float(self.max_pwm_entry.get()),float(self.step_entry.get()),float(self.interval_ms_entry.get()),limit)
  except (ValueError,OverflowError) as e:messagebox.showwarning('Automatic thrust',str(e));return
  if not self.tare_ok:messagebox.showwarning('Automatic thrust','TARE must be acknowledged in this session. Verify with a known weight before operating.');return
  if not messagebox.askyesno('Experimental automatic thrust','Confirmed load cell direction/calibration, manual ESC operation, secure motor mount, suitable thrust emergency limit and independent physical power cutoff? This controller is not safety-rated.'):return
  now=time.monotonic();nm=self.auto_feedback(now)
  if not nm or nm[1][1]['applied_pwm_us']!=1000 or nm[1][1]['motor_state']!='ARMED_IDLE' or abs(nm[0][1]['thrust_g'])>max(10.,ctl.target*.05):messagebox.showwarning('Automatic thrust','Both boards must be verified, fresh, tared, near zero, and Mega armed at 1000 µs.');return
  self.start_logs(['auto'])
  if 'auto' not in self.files:return
  ctl.begin(time.monotonic());self.auto=ctl;self.auto_last_sample=None;self.auto_status.set('RUNNING');self.auto_target.set(str(ctl.target));self.auto_error.set('—');self.auto_pwm.set('1000');self.event('auto','START',f'target={ctl.target},pwm_cap={ctl.max_pwm},step={ctl.step},interval_ms={int(ctl.interval*1000)},emergency_limit={ctl.limit}')
 def change_target(self):
  if self.auto is None:return
  try:
   self.auto.set_target(float(self.target_entry.get()))
   self.auto_target.set(str(self.auto.target));self.event('auto','TARGET_CHANGE',str(self.auto.target))
  except ValueError as e:messagebox.showwarning('Target',str(e))
 def abort_auto(self,reason):
  if self.auto is None:return
  ctl=self.auto;n=self.latest.get('nano');m=self.latest.get('mega')
  g=n[1].get('thrust_g') if n else None
  # Request STOP before writing fault records to disk.
  self.stop_pending=True;self.requested=1000;self.send('mega','STOP',True)
  if g is not None and math.isfinite(g):
   self.auto_actual.set(f'{g:.1f}');self.auto_error.set(f'{ctl.target-g:.1f}')
  self.write('auto',dict(timestamp=stamp(),elapsed_s=round(time.monotonic()-self.t0,3),target_g=ctl.target,soft_limit_g=ctl.soft_limit,hard_limit_g=ctl.limit,max_pwm_us=ctl.max_pwm,measured_g=g,filtered_g=round(ctl.filtered,3) if ctl.filtered is not None else '',error_g=round(ctl.target-g,3) if g is not None and math.isfinite(g) else '',requested_pwm_us=ctl.pwm,applied_pwm_us=m[1]['applied_pwm_us'] if m else '',action='FAULT: '+reason))
  self.event('auto','STOP',reason);self.stop_motor();self.auto_status.set('STOPPED: '+reason)
 def auto_tick(self,now):
  ctl=self.auto
  if ctl is None:return
  if 'auto' not in self.files:self.abort_auto('Automatic log stopped');return
  nm=self.auto_feedback(now)
  if not nm:self.abort_auto(self.feedback_issue(now) or 'Feedback unavailable');return
  n,m=nm;g=n[1]['thrust_g'];applied=m[1]['applied_pwm_us'];self.auto_actual.set(f'{g:.1f}');self.auto_elapsed.set(f'{max(0,now-ctl.start):.1f}')
  # Check raw limit on every tick, including repeated samples. Only adjust on a new sample.
  reason=ctl.safety(now,g,applied)
  if reason:self.abort_auto(reason);return
  seq=n[1]['nano_ms']
  if self.auto_last_sample is not None and seq<self.auto_last_sample:self.abort_auto('Nano reset');return
  if seq==self.auto_last_sample:
   if now-self.auto_sample_at>.6:self.abort_auto('Nano sample sequence stalled')
   return
  self.auto_last_sample=seq;self.auto_sample_at=now
  action,pwm=ctl.update(now,g,applied)
  self.auto_error.set(f'{ctl.target-g:.1f}');self.auto_pwm.set(str(ctl.pwm));self.auto_status.set(action)
  self.write('auto',dict(timestamp=stamp(),elapsed_s=round(now-self.t0,3),target_g=ctl.target,soft_limit_g=ctl.soft_limit,hard_limit_g=ctl.limit,max_pwm_us=ctl.max_pwm,measured_g=g,filtered_g=round(ctl.filtered,3) if ctl.filtered is not None else '',error_g=round(ctl.target-ctl.filtered,3),requested_pwm_us=ctl.pwm,applied_pwm_us=applied,action=action))
  if pwm is not None:
   if not self.send('mega',f'RUNPWM,{pwm}'):self.abort_auto('PWM send failed');return
   self.requested=pwm
 def event(self,k,d,s):
  self.vars['event'].set(f'{k}: {s}');self.write('events',{'timestamp':stamp(),'elapsed_s':round(time.monotonic()-self.t0,3),'device':k,'direction':d,'message':s})
 def packet(self,link,k,s,t,ts):
  if self.links.get(k) is not link:return
  p=s.split(',');head=p[0];verified=k in self.verified
  if head=='LINK_ERROR':self.event(k,'RX',s);self.disconnect(k);return
  if k=='nano' and head=='INFO':
   self.tare_ok=False;self.latest.pop(k,None)
   if self.auto is not None:self.abort_auto('Nano restarted')
  if k=='mega':
   self.rx_count[k]=self.rx_count.get(k,0)+1;self.raw_rx[k]=s[:110]
   self.diag(k,'RX',s)
   self.vars['serial_diag'].set(f'Mega RX #{self.rx_count[k]}: {s[:130]}')
  if k=='mega' and s=='INFO,MEGA_ESC_V15':
   self.verified.discard(k);self.latest.pop(k,None);self.raw_rx[k]='OLD V15 firmware; upload V15.2';self.vars[k].set('Old Mega firmware: upload V15.2');self.event(k,'OLD_FIRMWARE',s);return
  if k=='mega' and s=='INFO,MEGA_ESC_V15_2':
   if not verified:self.latest.pop(k,None);self.verified.add(k);self.vars[k].set('Mega verified '+link.port);self.stop_motor()
  if k=='nano' and (s.startswith('INFO,NANO_THRUST_RPM') or head in ('DATA','RAW') and len(p) in (7,4)):
   if not verified:
    self.verified.add(k);self.vars[k].set('Nano verified '+link.port)
    for cmd in ('GETCAL','GETPPR','GETRATE'):self.send(k,cmd)
  if k not in self.verified:
   if k=='mega' and head=='MOTOR' and len(p)==5:
    try:
     ms,st,pwm,freq=int(p[1]),p[2],int(p[3]),int(p[4])
     if ms>=0 and st in ('DISARMED','ARMING','ARMED_IDLE','MANUAL') and 1000<=pwm<=1600 and 50<=freq<=490:
      self.vars['state'].set(st+' (unverified)');self.vars['pwm'].set(str(pwm));self.vars['freq'].set(f'{freq} Hz')
    except ValueError:pass
   self.raw_rx[k]=s[:110];self.vars[k].set('Verifying '+link.port+' | RX: '+s[:65]);self.event(k,'UNVERIFIED_RX',s);return
  d={'timestamp':ts,'elapsed_s':round(t-self.t0,3)}
  try:
   if k=='nano' and head in ('DATA','RAW'):
    if head=='DATA' and len(p)==7:
     ms,raw,kg,n,rpm,ppr=int(p[1]),int(p[2]),float(p[3]),float(p[4]),float(p[5]),int(p[6]);assert all(map(math.isfinite,(kg,n,rpm)))
     d.update(nano_ms=ms,raw=raw,thrust_g=kg*1000,thrust_kg=kg,thrust_N=n,rpm=rpm,ppr=ppr,valid=1);self.vars['thrust'].set(f'{kg*1000:.2f}');self.hist['nt'].append(t-self.t0);self.hist['g'].append(kg*1000);self.hist['rpm'].append(rpm)
    elif head=='RAW' and len(p)==4:
     d.update(nano_ms=int(p[1]),raw=int(p[2]),rpm=float(p[3]),valid=0);self.vars['thrust'].set('Uncalibrated')
    else:return
    self.vars['rpm'].set(str(d['rpm']));self.vars['raw'].set(str(d['raw']));self.latest[k]=(t,d);self.write(k,d)
    if self.auto is not None:
     fault=feedback_fault(d['thrust_g'],self.auto.limit,self.auto.deadband) if d.get('valid') else 'Invalid or uncalibrated Nano feedback'
     if fault:self.abort_auto(fault)
     # ThrustController.update() consumes each fresh measurement in auto_tick();
     # no separate observe() method exists or is required.
    return
   if k=='mega' and head=='MOTOR' and len(p)==5:
    ms,st,pwm,freq=int(p[1]),p[2],int(p[3]),int(p[4]);assert st in ('DISARMED','ARMING','ARMED_IDLE','MANUAL') and 1000<=pwm<=1600
    if st=='DISARMED':self.requested=1000;self.stop_pending=False
    if self.auto is not None and st not in ('ARMED_IDLE','MANUAL'):self.abort_auto('Mega not armed')
    d.update(mega_ms=ms,motor_state=st,requested_pwm_us=self.requested,applied_pwm_us=pwm,frequency_hz=freq);self.latest[k]=(t,d);self.vars['state'].set(st);self.auto_arm_status.set(st);self.vars['pwm'].set(str(pwm));self.vars['freq'].set(f'{freq} Hz');self.hist['mt'].append(t-self.t0);self.hist['pwm'].append(pwm);self.write(k,d);return
   if k=='nano':
    if head=='ERR' or s.startswith('STATE,TARING') or s.startswith('STATE,CALIBRATING'):self.latest.pop(k,None);self.vars['thrust'].set('—')
    if self.auto is not None and (head=='ERR' or s.startswith('STATE,')):self.abort_auto('Nano sensor or calibration status changed')
    if s=='ACK,TARE':self.tare_ok=True
    for h,key in [('CAL','cal'),('PPR','ppr'),('RATE','rate')]:
     if head==h and len(p)>1:self.vars[key].set(p[1])
    if head=='ACK' and len(p)>2:
     key={'CALG':'cal','PPR':'ppr','RATE':'rate'}.get(p[1]);
     if key:self.vars[key].set(p[2])
   if k=='mega' and self.auto is not None and head in ('ERR','STOPPED','INFO'):self.abort_auto('Mega status: '+s)
   self.event(k,'RX',s)
  except (ValueError,AssertionError,IndexError):
   if self.auto is not None and head in ('DATA','RAW','MOTOR'):self.abort_auto(k+' invalid serial feedback: '+s[:100])
   self.event(k,'PARSE_ERROR',s)
 def choose_folder(self):
  if self.files:return
  f=filedialog.askdirectory();
  if f:self.folder=Path(f)
 def open_folder(self):
  self.folder.mkdir(parents=True,exist_ok=True);os.startfile(str(self.session or self.folder)) if os.name=='nt' else None
 def start_logs(self,keys):
  if not keys:return
  try:
   if not self.files:self.session=self.folder/datetime.now().strftime('%Y%m%d_%H%M%S_%f');self.session.mkdir(parents=True)
   for k in keys+['events']:
    if k in self.files:continue
    f=open(self.session/(k+'_'+datetime.now().strftime('%H%M%S_%f')+'.csv'),'w',newline='',encoding='utf-8');w=csv.DictWriter(f,fieldnames=FIELDS[k],extrasaction='ignore');w.writeheader();self.files[k]=(f,w)
    if k in self.loglabels:self.loglabels[k].set('RECORDING')
   self.vars['log'].set(str(self.session))
  except OSError as e:messagebox.showerror('Logging',str(e))
 def stop_logs(self,keys):
  for k in keys:
   if k in self.files:self.files.pop(k)[0].close()
   if k in self.loglabels:self.loglabels[k].set('OFF')
  if set(self.files)=={'events'}:self.files.pop('events')[0].close()
 def write(self,k,d):
  if k in self.files:
   try:f,w=self.files[k];w.writerow(d);f.flush()
   except OSError:self.stop_logs([k]);self.vars['log'].set('Write failed: '+k)
 def tick(self):
  now=time.monotonic()
  try:
   for i in range(300):
    try:self.packet(*self.q.get_nowait())
    except queue.Empty:break
   if now-self.last_id>1:
    self.last_id=now
    if 'mega' in self.links and 'mega' not in self.verified and now-self.link_start.get('mega',now)>=2:
     try:
      for cmd in ('ID','GETMOTOR'):
       self.links['mega'].send(cmd);self.diag('mega','TX',cmd)
      if now-self.link_start.get('mega',now)>5:
       rx=self.raw_rx.get('mega','');self.vars['mega'].set('Not verified | '+('RX: '+rx[:65] if rx else 'No serial reply; check firmware/115200'))
     except Exception as e:self.vars['mega'].set('Probe failed: '+str(e))
   now=time.monotonic();self.auto_tick(now)
   if now-self.last_hb>.25:
    self.last_hb=now
    if 'mega' in self.verified:
     m=self.latest.get('mega')
     if not m or now-m[0]>.75 or self.stop_pending:
      self.send('mega','STOP',True)
      if not m or now-m[0]>.75:self.vars['state'].set('STALE / STOP requested')
     else:self.send('mega','HB',True)
   if now-self.last_join>=1/int(self.join_rate.get()):
    self.last_join=now;d={'timestamp':stamp(),'elapsed_s':round(now-self.t0,3)};times=[]
    for k in ('nano','mega'):
     m=self.latest.get(k);age=max(0,(now-m[0])*1000) if m else None;fresh=bool(m and age<= (1200 if k=='nano' else 500) and k in self.verified);d[k+'_age_ms']=round(age,1) if age is not None else '';d[k+'_fresh']=int(fresh);d[k+'_connected']=int(k in self.verified)
     if fresh:d.update({a:b for a,b in m[1].items() if a not in ('timestamp','elapsed_s')});times.append(m[0])
    d['control_mode']='AUTO' if self.auto else 'MANUAL';d['target_g']=self.auto.target if self.auto else '';d['error_g']=self.auto_error.get() if self.auto else ''
    if self.auto:d.update(soft_limit_g=self.auto.soft_limit,hard_limit_g=self.auto.limit,max_pwm_us=self.auto.max_pwm)
    if len(times)==2:d['pair_gap_ms']=round(abs(times[0]-times[1])*1000,1)
    self.write('combined',d)
   if now-self.last_plot>.5:
    self.last_plot=now;h=self.hist
    for ax,line,(x,y) in zip(self.axes,self.curves,[('nt','g'),('nt','rpm'),('mt','pwm'),('rpm','g')]):line.set_data(list(h[x]),list(h[y]));ax.relim();ax.autoscale_view()
    self.canvas.draw_idle()
  except Exception as e:
   if self.auto is not None:self.abort_auto('GUI control exception: '+str(e))
   else:self.stop_motor()
  finally:self.r.after(20,self.tick)
 def close(self):
  self.stop_motor()
  for k in list(self.links):self.disconnect(k)
  self.stop_logs(list(self.files));self.r.destroy()
if __name__=='__main__':
 root=tk.Tk();App(root);root.mainloop()
