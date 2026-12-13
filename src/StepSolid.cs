using System;
using System.IO;
using System.Linq;
using System.Text;
using System.Collections.Generic;

namespace CamStudio {
// AP214 faceted boundary representation. All faces share vertex references.
internal class StepSolid {
    readonly TextWriter writer;
    int counter;
    StepSolid(TextWriter writer){this.writer=writer;}
    string Entity(string body){string id="#"+(++counter);writer.WriteLine(id+"="+body+";");return id;}
    static string List(IEnumerable<string> ids){return "("+string.Join(",",ids)+")";}
    static string Real(double value){
        string n=CamExport.N(value);
        if(!n.Contains(".")&&!n.Contains("E"))n+=".";
        return n;
    }
    string Point(Vec p,double z){return Entity("CARTESIAN_POINT('',("+Real(p.X)+","+Real(p.Y)+","+Real(z)+"))");}
    string Bound(IEnumerable<string> points,bool outer){
        string loop=Entity("POLY_LOOP('',"+List(points)+")");
        return Entity((outer?"FACE_OUTER_BOUND":"FACE_BOUND")+"('',"+loop+",.T.)");
    }
        string Face(string origin,double nx,double ny,double nz,params string[] bounds){
        string normal=Entity("DIRECTION('',("+Real(nx)+","+Real(ny)+","+Real(nz)+"))");
        string tangent=nz==0?Entity("DIRECTION('',(0.,0.,1.))"):Entity("DIRECTION('',(1.,0.,0.))");
        string axes=Entity("AXIS2_PLACEMENT_3D('',"+origin+","+normal+","+tangent+")");
        string plane=Entity("PLANE('',"+axes+")");
        return Entity("FACE_SURFACE('',"+List(bounds)+","+plane+",.T.)");
    }
    void Model(Vec[] outer,double height){
        var hole=Enumerable.Range(0,180).Select(i=>Vec.Polar(-2*Math.PI*i/180)*3).ToArray();
        var sides=new List<string>();var top=new List<string>();var bottom=new List<string>();
        foreach(var ring in new[]{outer,hole}){
            var lo=ring.Select(p=>Point(p,0)).ToArray();var hi=ring.Select(p=>Point(p,height)).ToArray();
            top.Add(Bound(hi,ring==outer));bottom.Add(Bound(lo.Reverse(),ring==outer));
            for(int i=0;i<ring.Length;i++){
                int j=(i+1)%ring.Length;
                Vec edge=ring[j]-ring[i];sides.Add(Face(lo[i],edge.Y,-edge.X,0,Bound(new[]{lo[i],lo[j],hi[j],hi[i]},true)));
            }
        }
        sides.Add(Face(Point(outer[0],height),0,0,1,top.ToArray()));sides.Add(Face(Point(outer[0],0),0,0,-1,bottom.ToArray()));
        string shell=Entity("CLOSED_SHELL('',"+List(sides)+")");
        string solid=Entity("FACETED_BREP('Cam',"+shell+")");
        string app=Entity("APPLICATION_CONTEXT('automotive design')");
        Entity("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,"+app+")");
        string pc=Entity("PRODUCT_CONTEXT('',"+app+",'mechanical')");
        string product=Entity("PRODUCT('Cam','Cam','',("+pc+"))");
        string formation=Entity("PRODUCT_DEFINITION_FORMATION('','',"+product+")");
        string dc=Entity("PRODUCT_DEFINITION_CONTEXT('part definition',"+app+",'design')");
        string def=Entity("PRODUCT_DEFINITION('design','',"+formation+","+dc+")");
        string shape=Entity("PRODUCT_DEFINITION_SHAPE('','',"+def+")");
        string mm=Entity("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))");
        string rad=Entity("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))");
        string sr=Entity("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())");
        string unc=Entity("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),"+mm+",'distance_accuracy_value','')");
        string ctx=Entity("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(("+unc+")) GLOBAL_UNIT_ASSIGNED_CONTEXT(("+mm+","+rad+","+sr+")) REPRESENTATION_CONTEXT('','3D'))");
        string rep=Entity("FACETED_BREP_SHAPE_REPRESENTATION('',("+solid+"),"+ctx+")");
        Entity("SHAPE_DEFINITION_REPRESENTATION("+shape+","+rep+")");
    }
    internal static void Write(string path,Vec[] outer,double height){
        if(!(height>0)||double.IsInfinity(height))throw new ArgumentException("凸轮厚度必须为有限正数。");
        double area=0;int winding=0;
        for(int i=0;i<outer.Length;i++){
            Vec a=outer[i],b=outer[(i+1)%outer.Length],v=b-a;
            double cross=a.X*b.Y-a.Y*b.X;area+=cross;
            if(a.Y<=0 && b.Y>0 && cross>0)winding++;
            if(b.Y<=0 && a.Y>0 && cross<0)winding--;
            double t=Math.Max(0,Math.Min(1,-a.Dot(v)/v.Dot(v)));
            if((a+v*t).Length<=3)throw new ArgumentException("中心孔与外轮廓相交。");
        }
        if(Math.Abs(winding)!=1 || Quality.Crossings(outer.Concat(new[]{outer[0]}).ToArray())!=0)
            throw new ArgumentException("实体需要无自交且包围中心孔的外轮廓。");
        if(area<0)outer=outer.Reverse().ToArray();
        using(var w=new StreamWriter(path,false,Encoding.ASCII)){
            w.WriteLine("ISO-10303-21;\r\nHEADER;\r\nFILE_DESCRIPTION(('Cam solid'),'2;1');");
            w.WriteLine("FILE_NAME('cam.step','"+DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss")+"',(''),(''),'CamStudio','CamStudio','');");
            w.WriteLine("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\r\nENDSEC;\r\nDATA;");
            new StepSolid(w).Model(outer,height);
            w.WriteLine("ENDSEC;\r\nEND-ISO-10303-21;");
        }
    }
}
}

