from pathlib import Path
import io, tarfile, cv2, numpy as np, openvino as ov
cv2.setNumThreads(1)
core=ov.Core()
models=[core.compile_model(p,'CPU',{'INFERENCE_NUM_THREADS':1,'INFERENCE_PRECISION_HINT':'f32'}) for p in ['assets/yolov5.xml','tools/t75_ax/t75_yolov5.onnx']]
clips=sorted(Path('logs/runs').glob('*/*.avi'),key=lambda p:p.stat().st_size,reverse=True)[:8]
count=0
with tarfile.open('tools/t75_ax/calibration.tar','w') as tar:
    for clip in clips:
        cap=cv2.VideoCapture(str(clip))
        n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        for j in range(min(n,8)):
            cap.set(cv2.CAP_PROP_POS_FRAMES,int((j+.5)*n/min(n,8)))
            ok,bgr=cap.read()
            if not ok:continue
            h,w=bgr.shape[:2]
            s=640/max(h,w)
            img=np.zeros((640,640,3),np.uint8)
            img[:int(h*s),:int(w*s)]=cv2.resize(bgr,(int(w*s),int(h*s)))
            if j==0:
                data=img[:,:,::-1].transpose(2,0,1)[None].astype(np.float32)/255
                a,b=[m([data])[0].copy() for m in models]
                print(clip.parent.name,a.shape,np.abs(a-b).max(),np.abs(a-b).mean(),flush=True)
                assert a.shape==b.shape==(1,25200,22) and np.allclose(a,b,atol=0.001,rtol=1e-4)
            raw=cv2.imencode('.png',img)[1].tobytes()
            info=tarfile.TarInfo('%04d.png'%count)
            info.size=len(raw)
            tar.addfile(info,io.BytesIO(raw))
            count+=1
        cap.release()
assert count>0
print('calibration frames:',count)
