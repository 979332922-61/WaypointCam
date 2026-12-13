using System;
using System.Collections.Generic;
using System.Linq;
using System.IO;
using System.IO.Compression;
using System.Text;
using System.Globalization;
using System.Web.Script.Serialization;

namespace CamStudio {
public static class Files {
    // MAT level 5 little-endian, real dense numeric matrices from design files.
    static byte[] Element(BinaryReader r,out int type){
        uint tag=r.ReadUInt32();type=(int)(tag&65535);int small=(int)(tag>>16);
        if(small>0){if(small>4)throw new InvalidDataException("MAT 数据标签错误。");return r.ReadBytes(4).Take(small).ToArray();}
        int length=r.ReadInt32();
        if(length<0 || length>32*1024*1024 || length>r.BaseStream.Length-r.BaseStream.Position)throw new InvalidDataException("MAT 数据长度超出范围。");
        byte[] bytes=r.ReadBytes(length);
        if(type!=15)r.BaseStream.Seek((8-length%8)%8,SeekOrigin.Current);
        return bytes;
    }
    static double ReadNumber(BinaryReader r,int t){
        switch(t){case 1:return r.ReadSByte();case 2:return r.ReadByte();case 3:return r.ReadInt16();case 4:return r.ReadUInt16();
        case 5:return r.ReadInt32();case 6:return r.ReadUInt32();case 7:return r.ReadSingle();case 9:return r.ReadDouble();
        case 12:return r.ReadInt64();case 13:return r.ReadUInt64();default:throw new InvalidDataException("未知的 MAT 数值类型。");}
    }
    static void ReadElements(BinaryReader r,Dictionary<string,object> data,int depth){
        int t;
        while(r.BaseStream.Position+8<=r.BaseStream.Length){
            var bytes=Element(r,out t);
            if(t==15){
                if(depth!=0 || bytes.Length<6)throw new InvalidDataException("MAT 压缩格式无效。");
                using(var z=new DeflateStream(new MemoryStream(bytes,2,bytes.Length-6),CompressionMode.Decompress))
                using(var m=new MemoryStream()){
                    byte[] chunk=new byte[8192];int count;
                    while((count=z.Read(chunk,0,chunk.Length))>0){if(m.Length+count>32*1024*1024)throw new InvalidDataException("MAT 数据过大。");m.Write(chunk,0,count);}
                    m.Position=0;ReadElements(new BinaryReader(m),data,depth+1);
                }
            }else if(t==14){
                using(var b=new BinaryReader(new MemoryStream(bytes))){
                    byte[] flags=Element(b,out t),dim=Element(b,out t);string name=Encoding.UTF8.GetString(Element(b,out t));
                    if(dim.Length!=8 || flags.Length<8 || name=="key")continue;
                    int cls=flags[0],rows=BitConverter.ToInt32(dim,0),cols=BitConverter.ToInt32(dim,4);
                    if(cls==4 && rows==1 && cols>=0 && cols<512){
                        byte[] raw=Element(b,out t);
                        data[name]=(t==16||t==1||t==2?Encoding.UTF8:Encoding.Unicode).GetString(raw).TrimEnd((char)0);
                        continue;
                    }
                    if(cls<6 || cls>15 || rows<=0 || cols<=0 || (long)rows*cols>500000)continue;
                    byte[] payload=Element(b,out t);using(var values=new BinaryReader(new MemoryStream(payload))){
                        if(rows*cols==1){data[name]=ReadNumber(values,t);continue;}
                        if(name=="weights" && rows==1 && cols==12){
                            data[name]=Enumerable.Range(0,12).Select(j=>ReadNumber(values,t)).ToArray();continue;
                        }
                        if(cols!=2)continue;
                        var arr=new double[rows][];for(int i=0;i<rows;i++)arr[i]=new double[2];
                        for(int j=0;j<2;j++)for(int i=0;i<rows;i++)arr[i][j]=ReadNumber(values,t);
                        data[name]=arr;
                    }
                }
            }
        }
    }
    public static Design ReadMat(string path){
        using(var r=new BinaryReader(File.OpenRead(path))){
            if(r.BaseStream.Length>32*1024*1024 || r.BaseStream.Length<128)throw new InvalidDataException("需要 MATLAB 5 格式的设计样例。");
            var header=r.ReadBytes(128);if(header[126]!=73 || header[127]!=77)throw new InvalidDataException("支持小端 MAT v5 样例。");
            var data=new Dictionary<string,object>();ReadElements(r,data,0);
            if(!data.ContainsKey("segments_num"))data["segments_num"]=17;
            if(data.ContainsKey("regenerate_controls"))data["regenerate_controls"]=Convert.ToDouble(data["regenerate_controls"])!=0;
            var d=new JavaScriptSerializer().ConvertToType<Design>(data);
            Validate(d);return d;
        }
    }
    public static void Validate(Design d){
        if(d==null || d.control_points==null || d.pathway_points==null || new[]{d.control_points,d.pathway_points}.Any(a=>a.Length<2||a.Length>500||a.Any(p=>p==null||p.Length!=2||p.Any(q=>double.IsNaN(q)||double.IsInfinity(q)))))
            throw new InvalidDataException("需要 2–500 行的二维必过点和控制点。");
        if(d.optimal_gradient!=null && (d.optimal_gradient.Length!=d.control_points.Length || d.optimal_gradient.Any(p=>p==null||p.Length!=2||p.Any(q=>double.IsNaN(q)||double.IsInfinity(q)))))
            throw new InvalidDataException("梯度矩阵与控制点不匹配。");
        if(d.weights!=null && (d.weights.Length!=12 || d.weights.Any(x=>double.IsNaN(x)||double.IsInfinity(x)||x<0||x>100)))
            throw new InvalidDataException("权重须为 12 个 0–100 的有限数。");
        if(d.car_type<1||d.car_type>5||d.dh<=0||d.i_total<=0||d.driving_y>=0)throw new InvalidDataException("样例车型或车辆参数无效。");
    }
    static string XY(Vec point){
        return point.X.ToString("G17",CultureInfo.InvariantCulture)+","+point.Y.ToString("G17",CultureInfo.InvariantCulture);
    }
    static void ThreePointArcs(StreamWriter writer,Vec[] points){
        int i=0;
        while(i+2<points.Length){
            Vec a=points[i],b=points[i+1],c=points[i+2],ab=b-a,bc=c-b;
            double cross=ab.X*bc.Y-ab.Y*bc.X;
            if(Math.Abs(cross)<1e-8*Math.Max(1,ab.Length*bc.Length)){
                writer.WriteLine("_.LINE");writer.WriteLine(XY(a));writer.WriteLine(XY(b));writer.WriteLine(XY(c));writer.WriteLine();
            }else{
                writer.WriteLine("_.ARC");writer.WriteLine(XY(a));writer.WriteLine(XY(b));writer.WriteLine(XY(c));
            }
            i+=2;
        }
        if(i+1<points.Length){
            writer.WriteLine("_.LINE");writer.WriteLine(XY(points[i]));writer.WriteLine(XY(points[i+1]));writer.WriteLine();
        }
    }
    public static void WritePoints(string path,Vec[] p,bool closed,int cadMode=0){
        if(p.Length<2)throw new ArgumentException("点数不足。");
        string ext=Path.GetExtension(path).ToLowerInvariant();
        using(var w=new StreamWriter(path,false,ext==".scr"?Encoding.ASCII:new UTF8Encoding(false))){
            if(ext!=".scr"){
                foreach(var point in p)w.WriteLine(ext==".txt"?XY(point).Replace(",","\t")+"\t0":XY(point));
                return;
            }
            if(cadMode==2)ThreePointArcs(w,p);
            else{
                bool spline=cadMode==1 && p.Length>=4;
                if(spline)w.WriteLine("(initcommandversion 1)");
                w.WriteLine(spline?"_.SPLINE":"_.PLINE");
                
                int count=closed && (p[0]-p[p.Length-1]).Length<1e-7?p.Length-1:p.Length;
                for(int i=0;i<count;i++)w.WriteLine(XY(p[i]));
                w.WriteLine(closed?"_Close":"");
                if(spline){w.WriteLine();if(!closed)w.WriteLine();}
            }
            if(closed){w.WriteLine("_.CIRCLE");w.WriteLine("0,0");w.WriteLine("_Diameter");w.WriteLine("6");}
        }
    }
}
}



