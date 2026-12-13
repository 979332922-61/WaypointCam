using System;
using System.Linq;
using System.Globalization;
using System.IO;
using System.Text;
using System.Collections.Generic;

namespace CamStudio {
public static class CamExport {
    public static readonly string[] Names={"scr_spline","scr_arc","scr_line","txt_sw","DXF","STEP","CSV"};
    public static readonly string[] Extensions={".scr",".scr",".scr",".txt",".dxf",".step",".csv"};
    internal static string N(double x){return x.ToString("G17",CultureInfo.InvariantCulture);}
    internal static void Atomic(string path, Action<string> write){
        string target=Path.GetFullPath(path);
        string temp=Path.Combine(Path.GetDirectoryName(target),Guid.NewGuid().ToString("N")+Path.GetExtension(target));
        try {
            write(temp);
            if(File.Exists(target))File.Replace(temp,target,null);else File.Move(temp,target);
        }finally{if(File.Exists(temp))File.Delete(temp);}
    }
    public static void Write(string path,int format,Vec[] points,bool closed,double thickness){
        if(format<0 || format>=Names.Length || !string.Equals(Path.GetExtension(path),Extensions[format],StringComparison.OrdinalIgnoreCase))
            throw new ArgumentException("文件扩展名与导出格式不一致。");
        if(points==null || points.Any(p=>double.IsNaN(p.X)||double.IsNaN(p.Y)||double.IsInfinity(p.X)||double.IsInfinity(p.Y)))throw new ArgumentException("坐标无效。");
        var unique=new List<Vec>();
        foreach(Vec p in points)if(unique.Count==0 || (unique.Last()-p).Length>1e-9)unique.Add(p);
        if(closed && unique.Count>1 && (unique.Last()-unique[0]).Length<1e-7)unique.RemoveAt(unique.Count-1);
        if(unique.Count<(closed?3:2))throw new ArgumentException("有效点数不足。");
        Vec[] ring=unique.ToArray();
        Atomic(path,temp=>{
            if(format==4)WriteDxf(temp,ring,closed);
            else if(format==5){
                if(!closed)throw new ArgumentException("STEP 需要闭合凸轮轮廓。");
                StepSolid.Write(temp,ring,thickness);
            }else if(format==3){
                // Close the XYZ curve by repeating the first point; the old
                // txt_sw branch wrote an open point list and left a visible gap.
                var seq=closed?ring.Concat(new[]{ring[0]}).ToArray():ring;
                Files.WritePoints(temp,seq,closed);
            }else{
                var seq=closed?ring.Concat(new[]{ring[0]}).ToArray():ring;
                Files.WritePoints(temp,seq,closed,format==0?1:format==1?2:0);
            }
        });
    }
    static void WriteDxf(string path,Vec[] points,bool closed){
        using(var w=new StreamWriter(path,false,Encoding.ASCII)){
            Action<int,string> pair=(code,val)=>{w.WriteLine(code);w.WriteLine(val);};
            pair(0,"SECTION");pair(2,"HEADER");pair(9,"$ACADVER");pair(1,"AC1009");
            pair(9,"$INSBASE");pair(10,"0");pair(20,"0");pair(30,"0");pair(0,"ENDSEC");
            pair(0,"SECTION");pair(2,"ENTITIES");pair(0,"POLYLINE");pair(8,"0");pair(66,"1");
            pair(10,"0");pair(20,"0");pair(30,"0");pair(70,closed?"1":"0");
            foreach(var p in points){
                pair(0,"VERTEX");pair(8,"0");pair(10,N(p.X));pair(20,N(p.Y));pair(30,"0");
            }
            pair(0,"SEQEND");pair(8,"0");
            if(closed){pair(0,"CIRCLE");pair(8,"0");pair(10,"0");pair(20,"0");pair(30,"0");pair(40,"3");}
            pair(0,"ENDSEC");pair(0,"EOF");
        }
    }
}
}

