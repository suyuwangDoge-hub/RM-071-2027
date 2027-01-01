"""Export the T75 OpenVINO IR to ONNX opset 13. Run from the assets directory."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import onnx
from onnx import helper as h, numpy_helper as nh

xml=ET.parse("yolov5.xml")
raw=Path("yolov5.bin").read_bytes()
edges={}
for e in xml.findall(".//edge"):
    edges.setdefault(e.get("to-layer"),{})[int(e.get("to-port"))]="v"+e.get("from-layer")
nodes=[]
weights={}
def ints(x):
    return [int(n) for n in x.split(",") if n.strip()]
for l in xml.findall(".//layer"):
    i=l.get("id")
    y="v"+i
    op=l.get("type")
    d=l.find("data")
    a=[v for k,v in sorted(edges.get(i,{}).items())]
    kw={}
    if op=="Parameter":
        assert i=="0" and d.get("shape")=="1,3,640,640"
        continue
    if op=="Result":
        result=a[0]
        continue
    if op=="Const":
        off=int(d.get("offset"))
        dt={"f16":"<f2","f32":"<f4","i64":"<i8"}[d.get("element_type")]
        weights[y]=np.frombuffer(raw[off:off+int(d.get("size"))],dt).reshape(ints(d.get("shape")))
        continue
    if op=="Convert":
        weights[y]=weights[a[0]].astype("float32")
        continue
    if op in ("Convolution","GroupConvolution"):
        w=weights[a[1]]
        if op=="GroupConvolution":
            kw["group"]=w.shape[0]
            weights[a[1]]=w.reshape(-1,*w.shape[2:])
        kw.update(strides=ints(d.get("strides")),pads=ints(d.get("pads_begin"))+ints(d.get("pads_end")))
        op="Conv"
    elif op=="MatMul":
        assert d.get("transpose_b")=="true"
        weights[a[1]]=weights[a[1]].T.copy()
    elif op=="Interpolate":
        op="Resize"
        a.insert(1,"")
        kw.update(mode="nearest",coordinate_transformation_mode="asymmetric",nearest_mode="floor")
    elif op in ("Swish","HSwish","HSigmoid"):
        assert len(a)==1
        hard=op!="Swish"
        nodes.append(h.make_node("HardSigmoid" if hard else "Sigmoid",a,[y+"s"],
                     **({"alpha":1/6,"beta":0.5} if hard else {})))
        if op=="HSigmoid":
            nodes[-1].output[0]=y
            continue
        op="Mul"
        a.append(y+"s")
    elif op=="ReduceMean": kw.update(axes=weights[a.pop()].tolist(),keepdims=1)
    elif op=="Transpose": kw.update(perm=weights[a.pop()].tolist())
    elif op=="Concat": kw.update(axis=int(d.get("axis")))
    elif op=="ReLU": op="Relu"
    elif op=="Multiply": op="Mul"
    else: assert op in ("Add","Reshape"),op
    nodes.append(h.make_node(op,a,[y],name=y,**kw))
used={v for n in nodes for v in n.input}
init=[nh.from_array(w,k) for k,w in weights.items() if k in used]
graph=h.make_graph(nodes,"T75",[h.make_tensor_value_info("v0",1,[1,3,640,640])],
    [h.make_tensor_value_info(result,1,[1,25200,22])],init)
model=h.make_model(graph,opset_imports=[h.make_opsetid("",13)],ir_version=8)
onnx.checker.check_model(model,full_check=True)
onnx.save(model,"t75_yolov5.onnx")
print(result,len(nodes),len(init))
