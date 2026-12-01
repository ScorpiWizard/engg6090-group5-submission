import sys, re
def unescape(v):
    out=[];i=0
    while i<len(v):
        c=v[i]
        if c=='\\' and i+1<len(v):
            n=v[i+1]; out.append({'s':' ','n':'\n','t':'\t','r':'\r','\\':'\\'}.get(n,'?'+n)); i+=2
        else: out.append(c); i+=1
    return ''.join(out)
def parse(p):
    groups={};g=None
    for ln in open(p,encoding='utf-8'):
        ln=ln.rstrip('\n')
        if not ln or ln.startswith('#'): continue
        m=re.fullmatch(r'\[([^\]]+)\]',ln)
        if m: g=m.group(1); groups[g]={}; continue
        assert g and '=' in ln, ln
        k,v=ln.split('=',1); groups[g][k]=unescape(v)
    return groups
VALID={'connection':{'id','uuid','type','autoconnect','autoconnect-priority','autoconnect-retries'},
 'wifi':{'mode','ssid','powersave','cloned-mac-address'},'wifi-security':{'key-mgmt','psk'},
 '802-1x':{'eap','identity','anonymous-identity','ca-cert','domain-suffix-match','phase2-auth','password','password-flags','system-ca-certs'},
 'ipv4':{'method','dhcp-timeout'},'ipv6':{'method','addr-gen-mode'}}
for p,exp in zip(sys.argv[1::2], sys.argv[2::2]):
    g=parse(p)
    for grp,kv in g.items():
        assert grp in VALID, grp
        bad=set(kv)-VALID[grp]; assert not bad, (grp,bad)
    pw = g.get('802-1x',{}).get('password') or g['wifi-security'].get('psk')
    print(p.split('/')[-1], 'groups', list(g), 'secret roundtrip', 'OK' if pw==exp else 'MISMATCH')
