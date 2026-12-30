from run import *
for n in ['hold_11_21530','F07','vault0']:
 p=q/'out'/(n+'_on_0')
 assert int((p/'counts.txt').read_text().split()[1])<=50 and not (p/'attempts.txt').stat().st_size
 run(n,'short',0,0)
