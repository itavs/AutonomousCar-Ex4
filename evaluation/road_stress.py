"""Deterministic projected road fixtures. No dynamical or camera calibration model."""
import cv2
import numpy as np

from physical_camera.board import BoardAnalyzer
from physical_camera.continuation import ContinuationAnalyzer


CASES = ('clean','thin','thick','short dashes','long gaps','uneven','narrow','wide',
         'bright','dark','shadow','blur','jpeg','pitch','offset','missing edge',
         'adjacent','severe blur','deep shade','occlusion','blank')
MODELS = (BoardAnalyzer, ContinuationAnalyzer)


def road(case='clean', bend=0, offset=0, heading=0):
    image = np.full((180,320,3),210,np.uint8)
    scale = {'narrow':.72,'wide':1.25}.get(case,1)
    offset += 32 if case=='offset' else 0
    pitch = 9 if case=='pitch' else 0
    thickness = {'thin':2,'thick':9}.get(case,5)
    def center(y):
        return 160+offset+heading*(160-y)+bend*((170-y)/60)**2
    for y in range(100,180-pitch):
        x = round(center(y))
        r = round(scale*(22+1.25*(y-100)))
        row = image[y+pitch]
        def ink(col,width):
            if 0 <= col < 320:
                row[max(0,col-width//2):col+(width+1)//2] = 15
        for sign in [-1,1]:
            if sign==1 and y<153 and case=='missing edge':
                continue
            jitter = round(4*np.sin(y*.31)) if case=='uneven' else 0
            ink(x+sign*r+jitter,thickness)
        if case=='adjacent':
            ink(x-2*r-12,4)
        for i,(start,length) in enumerate([(111,3),(119,4),(132,6),(151,10)]):
            if case=='long gaps' and i==2:
                continue
            if start<=y<start+(length//2 if case=='short dashes' else length):
                ink(x,6)
                if case=='adjacent':
                    ink(x-round(1.5*r)-6,5)
    if case=='blank':
        image[:]=255
    if case=='shadow':
        image[:,80:190] //= 2
    if case=='bright':
        image=cv2.convertScaleAbs(image,alpha=1.3,beta=28)
    if case=='dark':
        image=cv2.convertScaleAbs(image,alpha=.43)
    if case=='blur':
        image=cv2.blur(image,(11,3))
    if case=='severe blur':
        image=cv2.blur(image,(27,7))
    if case=='deep shade':
        image[:,60:250] //= 3
    if case=='occlusion':
        image[112:141,65:255] = 210
    return image,center(135-pitch),2*scale*(22+1.25*(35-pitch))


def stress():
    rows=[]
    for size in [(848,478),(1280,720)]:
        for case in CASES:
            hit=correct=bad=0
            errors=[]
            for bend in (-55,0,55):
                for offset in (-12,0,12):
                    image,x,width=road(case,bend,offset)
                    source=cv2.resize(image,size)
                    if case=='jpeg':
                        data=cv2.imencode('.jpg',source,[cv2.IMWRITE_JPEG_QUALITY,12])[1]
                        source=cv2.imdecode(data,cv2.IMREAD_COLOR)
                    small=cv2.resize(source,(320,180),interpolation=cv2.INTER_AREA)
                    a=ContinuationAnalyzer().update(small,0.)
                    if a.wheel is None:
                        continue
                    if case=='blank':
                        bad+=1
                        continue
                    predicted=next((u for u,v,_ in a.centers if v==135),None)
                    if predicted is not None:
                        hit+=1
                        errors.append(100*abs(predicted-x)/width)
                    expected='S' if bend==0 else 'R' if bend>0 else 'L'
                    correct+=a.direction==expected
                    bad+=a.confidence[-1] and a.direction!=expected
            rows.append([size[0],case,hit,correct,bad,
                         round(float(np.percentile(errors,95)),2) if errors else None])
    return rows


def timeline(model):
    phases = [('straight',{}),('entry',dict(bend=-55)),('reversal',dict(bend=55)),
              ('exit',{}),('offset',dict(offset=44)),('recenter',{}),
              ('heading',dict(heading=.75)),('realign',{})]
    series=[]
    for name,params in phases:
        image=road(**params)[0]
        for _ in range(15):
            a=model.update(image,len(series)/25)
            series.append(a.wheel)
    return phases,series


def delays():
    """Replay latest available observation on a 25 Hz decision clock."""
    rows=[]
    for factory in MODELS:
        phases,series=timeline(factory())
        for ms in [0,100,177,250,350]:
            lag=(ms+39)//40
            values=[]
            for i,(name,_) in enumerate(phases[1:],1):
                expected={'entry':-1,'reversal':1,'offset':1,'heading':1}.get(name,0)
                def meets(w):
                    if w is None:
                        return False
                    return abs(w-50)<=5 if expected==0 else (w-50)*expected>5
                start=i*15
                # Two consecutive matching samples, timestamp of the first.
                values.append(next((40*j for j in range(14)
                                    if all(meets(series[start+j+k-lag]) for k in (0,1))),None))
            rows.append([factory.__name__,ms,*values])
    return rows
