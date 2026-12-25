"""Tiny s-expression reader/writer for KiCad files."""
import re
class Q(str): pass          # quoted string
_t=re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')
def parse(s):
    st=[[]]; p=0
    while True:
        m=_t.match(s,p)
        if not m: break
        p=m.end()
        if m.group(1): st.append([])
        elif m.group(2): x=st.pop(); st[-1].append(x)
        elif m.group(3) is not None: st[-1].append(Q(m.group(3).replace('\\"','"').replace('\\\\','\\')))
        else: st[-1].append(m.group(4))
    return st[0][0]
def f(x):
    if isinstance(x,float): x=round(x,5); return ('%.5f'%x).rstrip('0').rstrip('.') if x else '0'
    return str(x)
def dump(x,d=0):
    if isinstance(x,list):
        flat=all(not isinstance(i,list) for i in x)
        if flat: return '('+' '.join(dump(i) for i in x)+')'
        return '('+' '.join(dump(i) for i in x if not isinstance(i,list))+''.join('\n'+'\t'*(d+1)+dump(i,d+1) for i in x if isinstance(i,list))+'\n'+'\t'*d+')'
    if isinstance(x,Q): return '"'+x.replace('\\','\\\\').replace('"','\\"').replace('\n','\\n')+'"'
    return f(x)
def get(x,k): return next((i for i in x if isinstance(i,list) and i and i[0]==k),None)
def all_(x,k): return [i for i in x if isinstance(i,list) and i and i[0]==k]
