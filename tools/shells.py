import sys, pickle, numpy as np, time
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorGen, XCAFDoc_ColorSurf
from OCP.TDF import TDF_LabelSequence
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import *
from OCP.TopoDS import TopoDS
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
t0=time.time(); src,dst=sys.argv[1],sys.argv[2]
doc=TDocStd_Document(TCollection_ExtendedString("doc"))
r=STEPCAFControl_Reader(); r.SetNameMode(True); r.SetColorMode(True); r.ReadFile(src); r.Transfer(doc)
st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct=XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
roots=TDF_LabelSequence(); st.GetFreeShapes(roots)
cs=TDF_LabelSequence(); st.GetComponents_s(roots.Value(1),cs,False)
def col(shape):
    q=Quantity_Color()
    for t in (XCAFDoc_ColorSurf,XCAFDoc_ColorGen):
        if ct.GetColor(shape,t,q): return (round(q.Red(),3),round(q.Green(),3),round(q.Blue(),3))
    return None
def mesh_shape(sh,lin=0.15):
    BRepMesh_IncrementalMesh(sh,lin,False,0.3,True)
    V=[];F=[];off=0
    ex=TopExp_Explorer(sh,TopAbs_FACE)
    while ex.More():
        f=TopoDS.Face_s(ex.Current()); loc=TopLoc_Location(); tri=BRep_Tool.Triangulation_s(f,loc)
        if tri is not None:
            tr=loc.Transformation(); rev=(f.Orientation()==TopAbs_REVERSED)
            for i in range(1,tri.NbNodes()+1):
                p=tri.Node(i).Transformed(tr); V.append((p.X(),p.Y(),p.Z()))
            for i in range(1,tri.NbTriangles()+1):
                a,b,c=tri.Triangle(i).Get(); F.append((a-1+off,c-1+off,b-1+off) if rev else (a-1+off,b-1+off,c-1+off))
            off+=tri.NbNodes()
        ex.Next()
    return np.array(V,float).reshape(-1,3),np.array(F,int).reshape(-1,3)
items=[]
for i in range(1,cs.Length()+1):
    c=cs.Value(i); sh=st.GetShape_s(c)          # includes placement
    ex=TopExp_Explorer(sh,TopAbs_SHELL); k=0
    while ex.More():
        s=ex.Current(); b=Bnd_Box(); BRepBndLib.Add_s(s,b,False); v=b.Get()
        g=GProp_GProps(); BRepGProp.SurfaceProperties_s(s,g)
        V,F=mesh_shape(s)
        items.append(dict(comp=i,idx=k,bbox=v,area=g.Mass(),color=col(s),V=V,F=F)); k+=1; ex.Next()
    if i>=2 or True: pass
print(src,"shells",len(items),round(time.time()-t0),"s")
pickle.dump(items,open(dst,"wb"))
