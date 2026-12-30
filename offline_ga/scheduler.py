"""Offline B2 patrol scheduling. Energy units are battery percentage points."""
import csv
import json
import math
import random
from pathlib import Path

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'output'
START, HOME = 'START', 'BASE'


def read(name):
    with (ROOT/name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def save(name, rows):
    with (OUT/name).open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def check(ok, message):
    if not ok:
        raise ValueError(message)


def number(x):
    v = float(x)
    check(math.isfinite(v), '数值必须有限')
    return v


class Model:
    def __init__(self):
        c = self.c = json.loads((ROOT/'config.json').read_text(encoding='utf-8-sig'))
        check(0 <= c['reserve_pct'] < c['battery_pct'] <= 100 and c['return_factor'] >= 1,
              '初始电量须高于保留电量，返程系数至少为 1')
        for k in ['speed_mps','max_distance_m','max_time_s','delay_reference_s','move_pct_per_m']:
            check(number(c[k]) > 0, k)
        check(number(c['idle_pct_per_s']) >= 0 and type(c['hard_deadlines']) is bool, '检查静止耗电和时间窗模式')
        check(len(c['weights']) == 3 and min(c['weights']) >= 0 and math.isclose(sum(c['weights']),1), '权重之和须为 1')
        check(c['population'] >= 5 and c['generations'] >= 1 and all(0 <= c[k] <= 1 for k in ('mutation','crossover')), '检查遗传参数')
        self.xy = {START:c['start'], HOME:c['charger']}
        self.tasks = {}
        self.names = {START:'出发', HOME:'充电站'}
        for row in read('tasks.csv'):
            i = row['id'].strip()
            check(i and i not in self.xy, '任务编号重复或保留字 '+i)
            self.xy[i] = [row['x'],row['y']]
            self.names[i] = row['name']
            t,p,a,b = map(number, (row['service_s'],row['priority'],row['earliest_s'],row['deadline_s']))
            check(t >= 0 and p > 0 and 0 <= a <= b, '检查任务 '+i)
            self.tasks[i] = t,p,a,b
        check(len(self.tasks) >= 2, '至少需要两个任务')
        self.xy = {i:(number(x),number(y)) for i,(x,y) in self.xy.items()}
        self.d = {(i,j):abs(x-u)+abs(y-v) for i,(x,y) in self.xy.items()
                  for j,(u,v) in self.xy.items()}
        seen = set()
        for r in read('overrides.csv'):
            key = i,j = r['from'],r['to']
            check(key in self.d and i != j and key not in seen, f'未知或重复点对 {key}')
            seen.add(key)
            raw = r['distance_m'].strip()
            v = math.inf if raw.upper() == 'X' else number(raw)
            check(v+1e-6 >= math.dist(self.xy[i],self.xy[j]), f'{key} 距离小于直线距离')
            self.d[key] = v

    def evaluate(self, route, detail=False):
        c,d = self.c,self.d
        prev = START
        dist = time = late = violation = 0.
        battery = c['battery_pct']
        reserve = c['reserve_pct']
        rate = c['move_pct_per_m']
        rows = []
        ontime = 0
        problems = set()
        for i in (*route, HOME):
            leg = d[prev,i]
            back = d[i,HOME]
            if math.isinf(leg) or math.isinf(back):
                bad = (True,math.inf,math.inf)
                return (bad, dict(status='路径或返程不可达'), []) if detail else bad
            service,p,a,b = self.tasks.get(i,(0,0,0,math.inf))
            dist += leg
            arrival = time + leg/c['speed_mps']
            wait = max(0,a-arrival)
            time = arrival + wait + service
            battery -= leg*rate + (wait+service)*c['idle_pct_per_s']
            need = reserve + back*rate*c['return_factor']
            if battery+1e-9 < need:
                violation += (need-battery)/100
                problems.add('返程电量不足')
            delay = max(0,time-b)
            late += p*delay
            ontime += int(i != HOME and delay <= 1e-9)
            if detail:
                rows.append(dict(id=i,name=self.names[i],priority=p,leg_m=leg,total_m=dist,
                                 arrival_s=arrival,wait_s=wait,service_s=service,finish_s=time,
                                 late_s=delay,battery_pct=battery,return_m=back,required_pct=need,
                                 margin_pct=battery-need))
            prev = i
        for value,limit,label in [(dist,c['max_distance_m'],'超里程'),(time,c['max_time_s'],'超时长')]:
            if value > limit+1e-9:
                violation += value/limit-1
                problems.add(label)
        delay_cost = late/c['delay_reference_s']
        if c['hard_deadlines'] and late > 1e-8:
            violation += delay_cost
            problems.add('违反时间窗')
        w1,w2,w3 = c['weights']
        used = c['battery_pct']-battery
        cost = w1*time/c['max_time_s'] + w2*used/(c['battery_pct']-reserve) + w3*delay_cost
        # Feasible always ranks before infeasible, then minimize violation.
        key = (bool(problems),violation,cost)
        if not detail:
            return key
        return key, dict(status='、'.join(sorted(problems)) or '可行',distance_m=dist,time_s=time,
                         used_pct=used,remaining_pct=battery,ontime_pct=100*ontime/len(route),
                         weighted_late_s=late,cost=cost),rows


def solve(m, improved):
    c = m.c
    rng = random.Random(c['seed'])
    ids = list(m.tasks)
    n,size = len(ids),c['population']
    def shuffle():
        return tuple(rng.sample(ids,n))

    def mutate(seq):
        seq = list(seq)
        i,j = rng.sample(range(n),2)
        seq[i],seq[j] = seq[j],seq[i]
        return tuple(seq)

    def cross(x,y):
        a,b = sorted(rng.sample(range(n+1),2))
        mid = x[a:b]
        rest = [i for i in y[b:]+y[:b] if i not in mid]
        return tuple(rest[n-b:])+mid+tuple(rest[:n-b])

    pop = [tuple(ids)]+[shuffle() for _ in range(size-1)]
    if improved:
        nearest = []
        while len(nearest)<n:
            last = nearest[-1] if nearest else START
            nearest.append(min((i for i in ids if i not in nearest),key=lambda i:m.d[last,i]))
        priority = sorted(ids,key=lambda i:(-m.tasks[i][1],m.tasks[i][3]))
        k = size//5
        for off,base in [(1,nearest),(1+k,priority)]:
            pop[off:off+k] = [tuple(base)]+[mutate(base) for _ in range(k-1)]
    cache = {}
    def score(route):
        if route not in cache:
            cache[route] = m.evaluate(route)
        return cache[route]
    history = []
    best = None
    stale = 0
    for gen in range(c['generations']+1):
        pop.sort(key=score)
        s = score(pop[0])
        history.append(None if s[0] else s[2])
        if gen == c['generations']:
            break
        stale = stale+1 if s == best else 0
        best = s
        children = pop[:2]
        reset = size//5 if improved and stale>=10 else 0
        if reset:
            stale = 0
        while len(children)<size-reset:
            x = min(rng.sample(pop,3),key=score)
            if rng.random()<c['crossover']:
                x = cross(x,min(rng.sample(pop,3),key=score))
            children.append(mutate(x) if rng.random()<c['mutation'] else x)
        pop = children+[shuffle() for _ in range(reset)]
    return pop[0],history

def plot(m, results, histories):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.sans-serif':['Microsoft YaHei','SimHei','Noto Sans CJK JP','Noto Sans CJK SC','DejaVu Sans'],
                        'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes = plt.subplots(2,2,figsize=(15,10),layout='constrained')
    fig.suptitle('B2   /   工厂巡检调度     •     离线仿真     |     箭头仅表示访问顺序',fontsize=17)
    for ax in axes.flat:
        ax.grid(alpha=.16)
        ax.set_axisbelow(True)
    for ax,idx,color in zip(axes[0],[0,2],['#64748b','#087970']):
        title,route,info,rows = results[idx]
        ax.set_title(title+'  ·  '+info['status']+ (f"    {info['distance_m']:.1f} m   {info['time_s']:.1f} s" if rows else ''))
        seq = [START,*route,HOME]
        for a,b in zip(seq,seq[1:]):
            ax.annotate('',m.xy[b],m.xy[a],arrowprops=dict(arrowstyle='-|>',color=color,lw=1.6,shrinkA=6,shrinkB=6))
        for j,i in enumerate(seq):
            x,y = m.xy[i]
            ax.scatter(x,y,s=85,marker='s' if i==HOME else 'o',color=color if i in m.tasks else '#dc6126')
            ax.annotate(f'{j}·{i}',(x,y),xytext=(0,8),textcoords='offset points',ha='center',fontsize=9)
        ax.margins(.14)
        ax.set(xlabel='X (m)',ylabel='Y (m)')
    ax = axes[1,0]
    for name,h,col in zip(['普通 GA','改进 GA'],histories,['#64748b','#087970']):
        ax.plot(h,label=name,color=col,lw=2)
    ax.legend()
    ax.set(title='最优可行目标值  ·  越低越好，空白表示尚无可行解',xlabel='迭代代数',ylabel='J')
    ax = axes[1,1]
    rows = results[2][3]
    if rows:
        ax.plot([r['battery_pct'] for r in rows],'o-',label='任务完成后电量',color='#087970')
        ax.plot([r['required_pct'] for r in rows],'s--',label='返程需求含冗余与保留电量',color='#dc6126')
        ax.set_xticks(range(len(rows)),[r['id'] for r in rows],rotation=40)
        ax.legend()
    ax.set(title='改进 GA  ·  逐站返程保障',ylabel='电量 (%)')
    fig.savefig(OUT/'dashboard.png',dpi=135)
    from PIL import Image
    with Image.open(OUT/'dashboard.png') as img:
        img.thumbnail((700,480))
        img.save(OUT/'preview.png')
    plt.close(fig)


def main():
    m = Model()
    OUT.mkdir(exist_ok=True)
    save('distances.csv',[{'from':i,**{j:m.d[i,j] for j in m.xy}} for i in m.xy])
    ga,h1 = solve(m,False)
    iga,h2 = solve(m,True)
    results,summary,details = [],[],[]
    for name,route in [('固定顺序',tuple(m.tasks)),('普通 GA',ga),('改进 GA',iga)]:
        _,info,rows = m.evaluate(route,True)
        results.append((name,route,info,rows))
        record = dict(method=name,route=' -> '.join([START,*route,HOME]),status=info['status'],
                      distance_m='',time_s='',used_pct='',remaining_pct='',ontime_pct='',weighted_late_s='',cost='')
        record.update(info)
        summary.append(record)
        details.extend(dict(method=name,status=info['status'],**r) for r in rows)
        print(name,info['status'],record['route'])
        if rows:
            print(f"  {info['distance_m']:.1f} m | {info['time_s']:.1f} s | 到站剩余 {info['remaining_pct']:.2f}% | 按时率 {info['ontime_pct']:.1f}%")
    save('summary.csv',summary)
    save('steps.csv',details or [dict(status='路径或返程不可达')])
    save('history.csv',[dict(generation=i,GA=a,IGA=b) for i,(a,b) in enumerate(zip(h1,h2))])
    feasible = [r for r in summary if r['status']=='可行']
    msg = '本次未找到可行方案，请勿执行候选路线'
    if feasible:
        best = min(feasible,key=lambda r:r['cost'])
        msg = best['method']+'  '+best['route']
    print(msg)
    (OUT/'recommendation.txt').write_text(msg,encoding='utf-8-sig')
    plot(m,results,[h1,h2])


if __name__ == '__main__':
    main()
