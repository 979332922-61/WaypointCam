using System;
using System.IO;
using System.Linq;
using System.Text;
namespace CamStudio {
internal static class MatProject {
    static void Element(BinaryWriter w,int tag,byte[] bytes){
        w.Write(tag);w.Write(bytes.Length);w.Write(bytes);w.Write(new byte[(8-bytes.Length%8)%8]);
    }
    static byte[] Ints(params int[] values){return values.SelectMany(BitConverter.GetBytes).ToArray();}
    static void Matrix(BinaryWriter file,string name,object value){
        int rows=1,cols=1,cls=6,type=9;
        byte[] bytes;
        if(value is string){
            var s=(string)value;cls=4;type=4;cols=s.Length;bytes=Encoding.Unicode.GetBytes(s);
        }else if(value is double[][]){
            var m=(double[][])value;rows=m.Length;cols=rows>0?m[0].Length:0;
            using(var ms=new MemoryStream())using(var w=new BinaryWriter(ms)){
                for(int j=0;j<cols;j++)for(int i=0;i<rows;i++)w.Write(m[i][j]);
                bytes=ms.ToArray();
            }
        }else{
            double[] nums=value as double[]??new[]{Convert.ToDouble(value)};
            cols=nums.Length;bytes=nums.SelectMany(BitConverter.GetBytes).ToArray();
        }
        using(var ms=new MemoryStream())using(var w=new BinaryWriter(ms)){
            Element(w,6,Ints(cls,0));Element(w,5,Ints(rows,cols));Element(w,1,Encoding.ASCII.GetBytes(name));Element(w,type,bytes);
            Element(file,14,ms.ToArray());
        }
    }
    internal static void Write(string path,Design design){
        CamExport.Atomic(path,temp=>{
            using(var w=new BinaryWriter(File.Create(temp))){
                w.Write(Encoding.ASCII.GetBytes("MATLAB 5.0 MAT-file, Created by CamStudio".PadRight(116)));
                w.Write(new byte[8]);w.Write((ushort)256);w.Write(Encoding.ASCII.GetBytes("IM"));
                foreach(var field in typeof(Design).GetFields()){
                    var value=field.GetValue(design);if(value!=null)Matrix(w,field.Name,value);
                }
                Matrix(w,"control_points_num",design.control_points.Length);
            }
        });
    }
}
}
