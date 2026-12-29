"""Selectable courses, units metres. Demonstrations are open-loop input scripts."""
import scenarios
import math
NAMES=('Ripples','Cross slope','Flat','Random hills','Step rails','Slalom')
def terrain(i,seed):
 return [dict(key=61.5,scale=1.15),dict(grade=(0.,-2*math.tan(math.radians(6)))),{},dict(seed=seed),dict(course="rails"),dict(course="weave")][i]
def sequence(i):
 if i in (0,2):return scenarios.SHOW
 def hold(t):return (t,0,0,0,0)
 def move(t,f=1,l=0):return (t,f,l,0,0)
 if i==5:
  return [hold(.60),move(3.64,0,1),move(5.20),move(7.28,0,-1),move(5.20),move(7.28,0,1),move(6.50),hold(3.)]
 return [hold(.6),move({1:8.,3:10.4,4:10.4}[i]),hold(4.)]
def duration(i):return sum(s[0] for s in sequence(i))
def at(i,t):
 for sec,*cmd in sequence(i):
  if t<sec-1e-8:return cmd
  t-=sec
 return [0,0,0,0]
