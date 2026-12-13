using System;
using System.Linq;
using System.Collections.Generic;
namespace CamStudio{
public static class Simulation {
    // Reconstruct travel from the theoretical cam, the active wheel and the starting pose.
    public static Vec[] Replay(List<Row> route,List<Row> cam,Vehicle v) {
        var replay=new Vec[route.Count];
        double yaw=v.heading;
        Vec rear=route[0].Front-Vec.Polar(yaw)*v.axle;
        // Interpolate radius against cam phase only over the driven sector.
        // The untraveled closure must not influence the end tangents.
        int n=route.Count;var radius=new double[n];var slope=new double[n];
        for(int i=0;i<n;i++)radius[i]=cam[i].Pitch.Length;
        for(int i=1;i<n-1;i++){
            double left=cam[i].Phase-cam[i-1].Phase,right=cam[i+1].Phase-cam[i].Phase;
            slope[i]=((radius[i]-radius[i-1])*right/left+(radius[i+1]-radius[i])*left/right)/(left+right);
        }
        slope[0]=(radius[1]-radius[0])/(cam[1].Phase-cam[0].Phase);
        slope[n-1]=(radius[n-1]-radius[n-2])/(cam[n-1].Phase-cam[n-2].Phase);
        for(int i=0;i<route.Count;i++){
            if(i>0){
                double distance=route[i].DriveS-route[i-1].DriveS;
                double span=cam[i].Phase-cam[i-1].Phase;
                int steps=Math.Max(4,(int)Math.Ceiling(distance/(0.1*v.axle)));
                for(int j=0;j<steps;j++){
                    double t=(j+0.5)/steps,u=1-t;
                    double r=u*u*(1+2*t)*radius[i-1]+t*t*(3-2*t)*radius[i]
                        +span*t*u*(u*slope[i-1]-t*slope[i]);
                    double ratio=(r-v.baseDiameter/2)/v.arm, steer;
                    switch(v.linkage){
                        case 1:steer=ratio;break;
                        case 2:case 3:
                            if(Math.Abs(ratio)>1+1e-9)throw new ArgumentException("推程超出正弦机构范围。");
                            steer=Math.Asin(Math.Max(-1,Math.Min(1,ratio)));break;
                        default:steer=Math.Atan(ratio);break;
                    }
                    double curvature=Math.Tan(steer)/v.axle;
                    double speedRatio=1+v.driveX*curvature;
                    if(speedRatio<=1e-8)throw new ArgumentException("主动轮在回算中停转。");
                    double arc=distance/(steps*speedRatio),turn=arc*curvature;
                    double length=Math.Abs(turn)<1e-8?arc:2*Math.Sin(turn/2)/curvature;
                    rear+=Vec.Polar(yaw+turn/2)*length;yaw+=turn;
                }
            }
            Vec f=Vec.Polar(yaw);replay[i]=rear+f*(v.axle+v.sensorY)+new Vec(f.Y,-f.X)*v.sensorX;
        }
        return replay;
    }
}
public class TrainingState{
    public Vec[] Gradient;
    public double Rate,Force;
}
public static class Quality{
    public static readonly string[] Names={"打卡偏移距离","控制点间距方差","控制点总长","控制点转角变化","控制点转角变速","前轮转角变速","前轮转角变加速","理论凸轮曲率","实际凸轮周长","实际凸轮交叉点","实际凸轮转角","凸轮压力角"};
    static double Cross(Vec a,Vec b){return a.X*b.Y-a.Y*b.X;}
    static double Turn(Vec a,Vec b){return Math.Atan2(Cross(a,b),a.Dot(b));}
    static double Rms(IEnumerable<double> a){double sum=0;int n=0;foreach(double x in a){sum+=x*x;n++;}return n==0?0:Math.Sqrt(sum/n);}
    static double[] Diff(double[] a){var d=new double[Math.Max(0,a.Length-1)];for(int i=0;i<d.Length;i++)d[i]=a[i+1]-a[i];return d;}
    static Vec[] Steps(Vec[] p){var v=new Vec[p.Length-1];for(int i=0;i<v.Length;i++)v[i]=p[i+1]-p[i];return v;}
    // Sweep segment bounding boxes to count crossings without testing all pairs.
    internal static int Crossings(Vec[] p){
        var order=Enumerable.Range(0,p.Length-1).OrderBy(i=>Math.Min(p[i].X,p[i+1].X)).ToArray();
        var active=new List<int>();int n=0;
        foreach(int i in order){
            Vec a=p[i],b=p[i+1];double left=Math.Min(a.X,b.X);
            active.RemoveAll(j=>Math.Max(p[j].X,p[j+1].X)<left);
            foreach(int j in active){
                if(Math.Abs(i-j)<=1 || Math.Abs(i-j)==p.Length-2)continue;
                Vec c=p[j],d=p[j+1];
                if(Cross(b-a,c-a)*Cross(b-a,d-a)<0 && Cross(d-c,a-c)*Cross(d-c,b-c)<0)n++;
            }
            active.Add(i);
        }
        return n;
    }
    public static double[] Evaluate(Vec[] controls,Vec[] marks,List<Row> route,List<Row> profile){
        Vec[] error;double[] where;
        double gate=Designer.Error(route,marks,out error,out where);
        var cp=Steps(controls);double[] len=cp.Select(v=>v.Length).ToArray();double mean=len.Average();
        var ct=new double[Math.Max(0,cp.Length-1)];for(int i=0;i<ct.Length;i++)ct[i]=Turn(cp[i],cp[i+1]);
        var steer=route.Select(r=>r.Steer).ToArray();var ds=Diff(route.Select(r=>r.FrontS).ToArray());
        var rate=Diff(steer);for(int i=0;i<rate.Length;i++)rate[i]/=Math.Max(ds[i],1e-8);
        var acceleration=Diff(rate);for(int i=0;i<acceleration.Length;i++)acceleration[i]/=Math.Max(1e-8,(ds[i]+ds[i+1])/2);
        var pitch=Steps(profile.Select(r=>r.Pitch).ToArray());var cam=profile.Select(r=>r.Cam).ToArray();var edges=Steps(cam);
        double curv=0,angle=0,pressure=0;
        for(int i=0;i<edges.Length;i++){
            int j=(i+1)%edges.Length;
            curv=Math.Max(curv,Math.Abs(Turn(pitch[i],pitch[j]))/Math.Max(1e-8,(pitch[i].Length+pitch[j].Length)/2));
            angle=Math.Max(angle,Math.Abs(Turn(edges[i],edges[j])));
            Vec radial=Vec.Polar((profile[i].Phase+profile[i+1].Phase)/2);
            pressure=Math.Max(pressure,Math.Atan2(Math.Abs(pitch[i].Dot(radial)),Math.Abs(Cross(radial,pitch[i]))));
        }
        return new[]{gate,len.Average(x=>(x-mean)*(x-mean)),len.Sum(),Rms(ct),Rms(Diff(ct)),Rms(rate),Rms(acceleration),curv,edges.Sum(e=>e.Length),(double)Crossings(cam),angle,pressure};
    }
    public static Vec[] Optimize(Vec[] controls,Vec[] marks,Vehicle v,int degree,int samples,int rounds,double[] weights,Func<bool> cancel,Action<int,double> progress,TrainingState memory=null){
        double lastStartSteer=0,lastMaxSteer=0;
        Func<Vec[],double[]> measure=p=>{
            var rows=Solver.Run(p,v,false,degree,samples);
            lastStartSteer=Designer.StartSteerDeg(rows);
            lastMaxSteer=rows.Max(r=>Math.Abs(r.Steer))*180/Math.PI;
            return Evaluate(p,marks,rows,Solver.CamProfile(rows,v));};
        var start=measure(controls);
        double[] floor={2,1,1,0.01,0.01,1e-6,1e-8,0.001,1,1,0.01,0.01};
        Func<double[],double> score=q=>Enumerable.Range(0,12).Sum(i=>q[i]*weights[i]/Math.Max(floor[i],start[i]));
        var best=(Vec[])controls.Clone();double cost=score(start);
        if(memory==null)memory=new TrainingState{Force=5,Rate=0.3};
        if(memory.Gradient==null || memory.Gradient.Length!=best.Length)memory.Gradient=new Vec[best.Length];
        var rng=new Random(312);progress(0,cost);
        for(int iter=1;iter<=rounds&&!cancel();iter++){
            var predicted=best.Select((p,i)=>p+memory.Gradient[i]).ToArray();
            predicted[0]=best[0];
            Vec[] winner=null;
            double step=memory.Force*Math.Pow(0.1,(double)(iter-1)/Math.Max(1,rounds));
            // Compare momentum alone with local proposals against the same baseline.
            for(int j=0;j<7;j++){
                var trial=(Vec[])predicted.Clone();
                if(j>0){
                    int k=rng.Next(1,trial.Length);
                    trial[k]+=Vec.Polar(rng.NextDouble()*Math.PI*2)*step;
                }
                try{double q=score(measure(trial));if(lastStartSteer<=Designer.StartSteerLimit && lastMaxSteer<=Designer.RepairSteerLimit && q<cost){winner=trial;cost=q;}}
                catch(ArgumentException){ }
            }
            for(int k=0;k<best.Length;k++){
                Vec shift=winner==null?new Vec():winner[k]-predicted[k];
                memory.Gradient[k]=memory.Gradient[k]*(1-memory.Rate)+shift*memory.Rate;
            }
            if(winner!=null)best=winner;
            if(iter%5==0||iter==rounds)progress(iter,cost);
        }
        return best;
    }
}
}
