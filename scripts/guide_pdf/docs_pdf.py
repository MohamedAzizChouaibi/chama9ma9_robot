"""Makes docs/cahier-des-charges.pdf and docs/roadmap.pdf from the text files in source-docs. Needs Chromium."""
import os,re,html,glob,subprocess
H=os.path.dirname(os.path.abspath(__file__)); R=os.path.dirname(os.path.dirname(H))
CSS='''@page{size:A4;margin:16mm 15mm}body{font:10.3pt/1.45 "DejaVu Sans",Arial,sans-serif;color:#1c1e22;margin:0}h1{font-size:21pt;margin:0 0 3mm}h2{font-size:15pt;margin:7mm 0 2mm;border-bottom:1px solid #d5d9e2;padding-bottom:1mm}h3{font-size:12pt;margin:5mm 0 2mm}h1,h2,h3{break-after:avoid;line-height:1.25}
p{margin:0 0 2.5mm}ul,ol{margin:0 0 3mm;padding-left:6mm}li{margin-bottom:1.2mm}a{color:#1d4fb3}code{font:9.2pt "DejaVu Sans Mono",monospace;background:#f1f3f7;padding:0 1mm;overflow-wrap:anywhere}pre{background:#f1f3f7;padding:3mm;font:8.6pt/1.4 "DejaVu Sans Mono",monospace;white-space:pre-wrap;break-inside:avoid}
table{border-collapse:collapse;width:calc(100% - 1px);margin:0 0 4mm;font-size:8.9pt;line-height:1.35}th,td{border:1px solid #c9cedb;padding:1.3mm 1.8mm;text-align:left;vertical-align:top}th{background:#eef1f7}tr{break-inside:avoid}thead{display:table-header-group}'''
def inline(s):
    keep=[]
    def k(x): keep.append(x); return '\0%d\0'%(len(keep)-1)
    s=re.sub(r'`([^`]+)`',lambda m:k('<code>%s</code>'%html.escape(m[1])),s)
    s=re.sub(r'\\([_*#|\[\]])',lambda m:k(m[1]),s)
    s=re.sub(r'\[([^\]]+)\]\(([^)]+)\)',lambda m:k('<a href="%s">'%html.escape(m[2]))+m[1]+k('</a>'),s)
    s=re.sub(r'\*\*(.+?)\*\*',r'<b>\1</b>',html.escape(s,quote=False)); s=re.sub(r'(?<![\w*])\*([^*\s][^*]*)\*(?![\w*])',r'<i>\1</i>',s)
    while '\0' in s: s=re.sub('\0(\\d+)\0',lambda m:keep[int(m[1])],s)
    return s
def convert(t):
    L=t.split('\n'); o=[]; i=0; new=re.compile(r'#{1,4} |\||```|\s*(?:[-*]|\d+\.) |-{3,}$')
    while i<len(L):
        l=L[i]
        if not l.strip(): i+=1
        elif l.startswith('```'):
            j=i+1
            while not L[j].startswith('```'): j+=1
            o.append('<pre>%s</pre>'%html.escape('\n'.join(L[i+1:j]))); i=j+1
        elif m:=re.match(r'(#{1,4}) (.*)',l): o.append('<h%d>%s</h%d>'%(len(m[1]),inline(m[2]),len(m[1]))); i+=1
        elif re.match(r'-{3,}$',l): o.append('<hr>'); i+=1
        elif l.startswith('|'):
            r=[]
            while i<len(L) and L[i].startswith('|'): r.append([c.strip() for c in L[i].strip().strip('|').split('|')]); i+=1
            assert len({len(x) for x in r})==1,('uneven table',r[0],[len(x) for x in r])
            o.append('<table><thead><tr>%s</tr></thead><tbody>%s</tbody></table>'%(''.join('<th>%s</th>'%inline(c) for c in r[0]),''.join('<tr>%s</tr>'%''.join('<td>%s</td>'%inline(c) for c in x) for x in r[2:])))
        elif m:=re.match(r'([-*]|\d+\.) ',l):
            tag='ol' if m[1][0].isdigit() else 'ul'; pat=r'\d+\. ' if tag=='ol' else r'[-*] '; it=[]
            while i<len(L) and (re.match(pat,L[i]) or L[i].startswith('  ')):
                if re.match(pat,L[i]): it.append(inline(re.sub('^'+pat,'',L[i])))
                else: it[-1]+=' '+inline(L[i].strip())
                i+=1
            o.append('<%s>%s</%s>'%(tag,''.join('<li>%s</li>'%x for x in it),tag))
        else:
            p=[]
            while i<len(L) and L[i].strip() and not(p and new.match(L[i])): p.append(L[i]); i+=1
            o.append('<p>%s</p>'%''.join(inline(x[:-1])+'<br>' if x.endswith('\\') else inline(x)+' ' for x in p))
    return ''.join(o)
if __name__=='__main__':
    C=(glob.glob('/opt/pw-browsers/chromium/chrome-linux/chrome') or ['chromium'])[0]
    for n in('cahier-des-charges','roadmap'):
        t=open(H+'/source-docs/%s.md'%n).read(); f=H+'/%s.tmp.html'%n
        open(f,'w').write('<!DOCTYPE html><html lang="en"><meta charset="utf-8"><title>%s</title><style>%s</style><body>%s</body></html>'%(html.escape(t.split('\n')[0].strip('# ')),CSS,convert(t)))
        subprocess.run([C,'--headless','--no-sandbox','--disable-gpu','--no-pdf-header-footer','--generate-pdf-document-outline','--print-to-pdf='+H+'/%s.tmp.pdf'%n,'file://'+f],capture_output=True,check=True)
        os.replace(H+'/%s.tmp.pdf'%n,R+'/docs/%s.pdf'%n); os.remove(f); print('made docs/%s.pdf'%n)
