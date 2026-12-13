using System;
using System.Collections.Generic;
using System.Linq;

namespace CamStudio {
public struct Vec {
    public double X,Y;
    public Vec(double x,double y){ X=x; Y=y; }
    public static Vec operator +(Vec a,Vec b){return new Vec(a.X+b.X,a.Y+b.Y);}
    public static Vec operator -(Vec a,Vec b){return new Vec(a.X-b.X,a.Y-b.Y);}
    public static Vec operator *(Vec a,double k){return new Vec(a.X*k,a.Y*k);}
    public double Length {get{return Math.Sqrt(X*X+Y*Y);}}
    public double Dot(Vec b){return X*b.X+Y*b.Y;}
    public static Vec Polar(double angle){return new Vec(Math.Cos(angle),Math.Sin(angle));}
}
public class Vehicle {
    public double wheel,ratio,arm,baseDiameter,pin,axle,driveX,sensorX,sensorY,heading;
    public int linkage;
    public double thickness, drivenX, drivenY;
}
public class Row {
    public Vec Front,Sensor,Rear,Drive,Driven,Pitch,Cam;
    public double FrontS,DriveS,Steer,Phase,Lift;
}
public static class Solver {
    // Cubic Hermite interpolation with chord-length parameters and one-sided end tangents.
    public static List<Vec> Route(Vec[] p) {
        if(p.Length<2 || p.Length>500) throw new ArgumentException("请输入 2 至 500 个坐标点。");
        double[] chord=new double[p.Length-1];
        for(int i=0;i<chord.Length;i++){
            chord[i]=(p[i+1]-p[i]).Length;
            if(chord[i]<0.001)throw new ArgumentException("相邻点重合，请检查第 "+(i+1)+" 行。");
        }
        Vec[] tangent=new Vec[p.Length];
        tangent[0]=(p[1]-p[0])*(1/chord[0]);
        int end=p.Length-1;
        tangent[end]=(p[end]-p[end-1])*(1/chord[end-1]);
        for(int i=1;i<end;i++) tangent[i]=(p[i+1]-p[i-1])*(1/(chord[i-1]+chord[i]));
        var path=new List<Vec>{p[0]};
        for(int i=0;i<end;i++){
            int n=(int)Math.Max(8,Math.Ceiling(chord[i]/3));
            if(path.Count+n>150000)throw new ArgumentException("路线过长，请检查毫米单位。");
            for(int j=1;j<=n;j++){
                double t=(double)j/n,u=1-t;
                path.Add(p[i]*(u*u*(1+2*t))+p[i+1]*(t*t*(3-2*t))
                    +tangent[i]*(t*u*u*chord[i])-tangent[i+1]*(t*t*u*chord[i]));
            }
        }
        return path;
    }
    // Each overlapping window contributes one Bernstein curve. Blend by u*(1-u),
    // preserve the end points and reuse the same basis for every window.
    static List<Vec> BlendedBezier(Vec[] points, int degree, int subdivisions, out Vec[] velocity) {
        if(points.Length < 2 || points.Length > 500) throw new ArgumentException("控制点数量须在 2 至 500 之间。");
        if(degree < 1 || degree > 40 || subdivisions < 2 || subdivisions > 64)
            throw new ArgumentException("贝塞尔阶数须在 1 至 40 之间，插值数量须在 2 至 64 之间。");
        degree = Math.Min(degree, points.Length-1);
        int last = subdivisions*(points.Length-1);
        int count=points.Length;
        var knot=new Vec[count];var weightSum=new double[count];
        var basis=new double[degree+1];
        for(int j=1;j<degree;j++){
                                          // Emphasize window interiors slightly, calibrated on visible reference curves.
            double u=(double)j/degree,weight=Math.Pow(u*(1-u),1.2);
            basis[0]=Math.Pow(1-u,degree);
            for(int k=1;k<=degree;k++)basis[k]=basis[k-1]*(degree-k+1)/k*u/(1-u);
            for(int start=0;start+degree<count;start++){
                Vec point=new Vec();
                for(int k=0;k<=degree;k++)point+=points[start+k]*basis[k];
                knot[start+j]+=point*weight;weightSum[start+j]+=weight;
            }
        }
        for(int i=0;i<count;i++)knot[i]=weightSum[i]>0?knot[i]*(1/weightSum[i]):points[i];
        // Fit one C2 cubic through the blended knots. Evaluating overlapping
        // windows independently between knots introduced jumps in steering.
        var tangent=new Vec[count];
        var upper=new double[count];
        tangent[0]=points[1]-points[0];tangent[count-1]=points[count-1]-points[count-2];
        for(int i=1;i<count-1;i++){
            double diagonal=4-upper[i-1];
            upper[i]=1/diagonal;
            tangent[i]=((knot[i+1]-knot[i-1])*3-tangent[i-1])*(1/diagonal);
        }
        for(int i=count-2;i>0;i--)tangent[i]-=tangent[i+1]*upper[i];
        velocity=new Vec[last+1];
        velocity[0]=tangent[0]*(1.0/subdivisions);
        var path=new List<Vec>(last+1){knot[0]};
        for(int i=0;i<count-1;i++){
            for(int j=1;j<=subdivisions;j++){
                double t=(double)j/subdivisions,u=1-t;
                velocity[i*subdivisions+j]=((knot[i+1]-knot[i])*(6*t*u)
                    +tangent[i]*(u*(1-3*t))+tangent[i+1]*(t*(3*t-2)))*(1.0/subdivisions);
                path.Add(knot[i]*(u*u*(1+2*t))+knot[i+1]*(t*t*(3-2*t))
                    +tangent[i]*(t*u*u)-tangent[i+1]*(t*t*u));
            }
        }
        return path;
    }
    static double Turn(Vec step,double heading,double offset){
        return (-step.X*Math.Sin(heading)+step.Y*Math.Cos(heading))/offset;
    }
    public static List<Row> Run(Vec[] points, Vehicle v,bool sensorInput, int degree=0, int subdivisions=17) {
        if(Math.Min(Math.Min(v.wheel,v.ratio),Math.Min(v.axle,v.baseDiameter))<=0 || v.arm<=0 || v.pin<0 || v.thickness<0)
            throw new ArgumentException("直径、传动比、轴距和机构系数须为正，推杆半径须非负。");
        double offset=v.axle+(sensorInput?v.sensorY:0);
        if(offset<1)throw new ArgumentException("路线参考点需在后轴前方至少 1 mm。");
        Vec[] velocity=null;
        var path=degree==0 ? Route(points) : BlendedBezier(points,degree,subdivisions,out velocity); var rows=new List<Row>();
        double yaw=v.heading,fs=0,ds=0;
        for(int i=0;i<path.Count;i++){
            if(i>0){
                Vec delta=path[i]-path[i-1];
                Vec begin=velocity==null?delta:velocity[i-1];
                Vec end=velocity==null?delta:velocity[i];
                // Simpson's identity is exact for the derivative of a cubic.
                Vec mid=(delta*6-begin-end)*0.25;
                double k1=Turn(begin,yaw,offset), k2=Turn(mid,yaw+k1/2,offset);
                double k3=Turn(mid,yaw+k2/2,offset), k4=Turn(end,yaw+k3,offset);
                double dy=(k1+2*k2+2*k3+k4)/6;
                double travel=(begin.Dot(Vec.Polar(yaw))+2*mid.Dot(Vec.Polar(yaw+k1/2))
                    +2*mid.Dot(Vec.Polar(yaw+k2/2))+end.Dot(Vec.Polar(yaw+k3)))/6
                    +(v.driveX-(sensorInput?v.sensorX:0))*dy;
                if(velocity!=null && !sensorInput)fs+=(begin.Length+4*mid.Length+end.Length)/6;
                if(travel<=0)throw new ArgumentException("主动轮出现停转或倒转，请核对发车方向、路线顺序和轮偏距。");
                ds+=travel; yaw+=dy;
            }
            Vec f=Vec.Polar(yaw),right=new Vec(f.Y,-f.X),off=right*v.sensorX+f*v.sensorY;
            Vec front=sensorInput?path[i]-off:path[i];
            if(i>0 && (velocity==null||sensorInput))fs+=(front-rows[i-1].Front).Length;
            Vec direction=velocity!=null?velocity[i]:path[Math.Min(i+1,path.Count-1)]-path[Math.Max(0,i-1)];
            double omega=Turn(direction,yaw,offset);
            double forward=direction.Dot(f)-(sensorInput?v.sensorX:0)*omega;
            if(forward<=0)throw new ArgumentException("当前模型只支持前进路线，请核对起始朝向和急弯。");
            double steer=Math.Atan2(v.axle*omega,forward);
            double lift;
            switch(v.linkage) {
                case 1: lift=v.arm*steer;break; // rack
                case 2: case 3: lift=v.arm*Math.Sin(steer);break;
                default: lift=v.arm*Math.Tan(steer);break;
            }
            double phase=2*ds/(v.wheel*v.ratio);
            double radius=v.baseDiameter/2+lift;
            if(radius<=v.pin)throw new ArgumentException("理论半径不足以容纳推杆，请核对基圆与行程。");
            rows.Add(new Row{Front=front,Sensor=front+off,Rear=front-f*v.axle,Drive=front+right*v.driveX-f*v.axle,Driven=front+right*v.drivenX+f*v.drivenY,FrontS=fs,DriveS=ds,Steer=steer,
                Phase=phase,Lift=lift,Pitch=Vec.Polar(phase)*radius});
        }
        ApplyEnvelope(rows,v,false);
        return rows;
    }

    // Close the unused sector without compressing the measured drive phase.
    // Return independent rows so closure cannot create fictitious chassis travel.
    public static List<Row> CamProfile(List<Row> travel, Vehicle v) {
        var rows=travel.Select(r=>new Row{Pitch=r.Pitch,Phase=r.Phase,Steer=r.Steer}).ToList();
        var first=rows[0]; var last=rows[rows.Count-1];
        double gap=2*Math.PI-last.Phase;
        if(gap < -1e-7) throw new ArgumentException("路段需要超过一圈凸轮。请检查传动比或缩短路线，再导出单圈轮廓。");
        int steps=Math.Max(1,(int)Math.Ceiling(gap*180/Math.PI));
        if(gap>1e-7){
            for(int i=1;i<steps;i++){
                double u=(double)i/steps,phase=last.Phase+gap*u;
                double radius=last.Pitch.Length*(1-u)+first.Pitch.Length*u;
                rows.Add(new Row{Phase=phase,Pitch=Vec.Polar(phase)*radius,Steer=last.Steer*(1-u)+first.Steer*u});
            }
        }else{
            if((last.Pitch-first.Pitch).Length>1e-4)throw new ArgumentException("首尾推程不同，整圈端点无法连续闭合。");
            rows.RemoveAt(rows.Count-1);
        }
        ApplyEnvelope(rows,v,true);
        rows.Add(new Row{Phase=2*Math.PI,Steer=first.Steer,Pitch=first.Pitch,Cam=first.Cam});
        return rows;
    }

    static void ApplyEnvelope(List<Row> rows,Vehicle v,bool periodic) {
        int n=rows.Count;
        var centers=new Vec[n];
        for(int i=0;i<n;i++){
            var radial=Vec.Polar(rows[i].Phase);
            // The limiting face of an inclined follower is nearer the cam axis.
            double faceShift=v.linkage==4 ? Math.Abs(Math.Tan(rows[i].Steer))*v.thickness/2 : 0;
            centers[i]=rows[i].Pitch-radial*faceShift;
        }
        for(int i=0;i<n;i++){
            int prev=i==0?(periodic?n-1:0):i-1;
            int next=i==n-1?(periodic?0:n-1):i+1;
            Vec tangent=centers[next]-centers[prev];
            if(tangent.Length<1e-10)throw new ArgumentException("轮廓切向退化。");
            Vec normal=new Vec(-tangent.Y,tangent.X)*(1/tangent.Length);
            Vec radial=Vec.Polar(rows[i].Phase), azimuth=new Vec(-radial.Y,radial.X);
            // Local ellipse support in the inward normal direction.
            double stretch=v.linkage==4?1/Math.Cos(rows[i].Steer):1;
            double nr=normal.Dot(radial),na=normal.Dot(azimuth);
            double length=Math.Sqrt(nr*nr*stretch*stretch+na*na);
            rows[i].Cam=centers[i]+(radial*(stretch*stretch*nr)+azimuth*na)*(v.pin/length);
        }
    }
}
}

