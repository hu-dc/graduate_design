from run import *
# Equal-size disjoint CPU sets. Each pair keeps a single affinity.
def repeat(job):
 slot,n=job
 while not all((q/"logs"/(s+".ready")).exists()for s in ["logistics0","tunnel1"]) or not (q/"logs"/(n+".ldone")).exists() or not (q/"logs"/(n+".gdone")).exists() or (slot==-3 and not(q/"logs/logistics1.ready").exists()):time.sleep(3)
 for rep in [1,2]:
  for m in (['on','off'] if rep==1 else ['off','on']):run(n,m,rep,slot)
if __name__=='__main__':
 ns=[n for n in paths if n.endswith('0')]
 with ThreadPoolExecutor(5)as pool:list(pool.map(repeat,zip(range(-7,-2),ns)))
