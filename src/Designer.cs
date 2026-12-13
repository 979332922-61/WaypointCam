using System;
using System.Linq;
using System.Collections.Generic;
namespace CamStudio {
// Iterative local correction against ordered checkpoints on the sensor path.
public static class Designer {
    // v6 sanity guard, not the design delta_max: a route whose first samples
    // already demand a huge steer is an endpoint/optimizer artifact.
    public const double StartSteerLimit=35.0;
    public static double StartSteerDeg(List<Row> rows){
        if(rows==null || rows.Count==0)return 0;
        int n=Math.Min(rows.Count,Math.Max(3,rows.Count/50));
        double m=0;
        for(int i=0;i<n;i++)m=Math.Max(m,Math.Abs(rows[i].Steer));
        return m*180/Math.PI;
    }
    // Repair acceptance targets (v6 quick tool, not the final design spec):
    // prefer a candidate below these; otherwise keep the smoothest one.
    public const double RepairSteerLimit=25.0;
    public const double RepairGateLimit=10.0;
    // Pull a pathological first segment back in front of the start pose. A
    // control[1] behind the start (or a first segment far off the heading) makes
    // the blended Bezier start tangent fight the launch heading, and phase 0 of
    // the cam gets a deep notch that no route turn explains.
    public static Vec[] FixStartHook(Vec[] controls,Vehicle v){
        if(controls==null || controls.Length<3)return controls;
        var clone=(Vec[])controls.Clone();
        double mean=0;
        for(int i=0;i+1<clone.Length;i++)mean+=(clone[i+1]-clone[i]).Length;
        mean/=Math.Max(1,clone.Length-1);
        Vec d=clone[1]-clone[0];
        double diff=Math.Abs(Math.IEEERemainder(Math.Atan2(d.Y,d.X)-v.heading,2*Math.PI));
        if(d.Length<0.5*mean || diff>0.35){
            clone[1]=clone[0]+Vec.Polar(v.heading)*Math.Max(mean,(clone[2]-clone[0]).Length*0.5);
        }
        return clone;
    }
    // Evaluate a candidate polygon: start steer, whole-route max steer and the
    // worst ordered checkpoint gate (DP assignment, perpendicular distance).
    // Returns maxSteer, or PositiveInfinity when the route is not feasible.
    public static double Evaluate(Vec[] c,Vehicle v,Vec[] marks,int degree,int subdivisions,out double startSteer,out double maxSteer,out double worstGate){
        startSteer=double.PositiveInfinity;maxSteer=double.PositiveInfinity;worstGate=double.PositiveInfinity;
        if(c==null || c.Length<2 || marks==null || marks.Length<2)return maxSteer;
        try{
            var rows=Solver.Run(c,v,false,degree,subdivisions);
            startSteer=StartSteerDeg(rows);
            maxSteer=rows.Max(r=>Math.Abs(r.Steer))*180/Math.PI;
            int index;worstGate=WorstOrderedGate(rows,marks,out index);
        }catch(ArgumentException){}
        return maxSteer;
    }
    public static double WorstOrderedGate(List<Row> rows,Vec[] marks,out int index){
        index=-1;
        // True ordered gate: nearest point on the assigned segment (with one
        // neighbour each side), free t. Error()'s clamped correction vector
        // includes along-track distance and would over-report the gate.
        Vec[] correction;double[] where;
        Error(rows,marks,out correction,out where);
        double worst=0;
        for(int i=0;i<marks.Length;i++){
            int j=(int)Math.Floor(where[i]);
            double g=double.PositiveInfinity;
            for(int k=Math.Max(0,j-1);k<=Math.Min(rows.Count-2,j+1);k++){
                Vec ab=rows[k+1].Sensor-rows[k].Sensor;
                double d=ab.Dot(ab);
                double t=d<1e-12?0:Math.Max(0,Math.Min(1,ab.Dot(marks[i]-rows[k].Sensor)/d));
                g=Math.Min(g,(rows[k].Sensor+ab*t-marks[i]).Length);
            }
            if(i==0 || g>worst){worst=g;index=i;}
        }
        return worst;
    }
    // Deterministic direct repair (no candidate comparison). A healthy current
    // polygon (start <=35 deg, max <=25 deg) is bent locally with Adapt. An
    // unhealthy one switches to the first same-route embedded polygon as its
    // initialization and then Adapts; without one it starts from Seed+Improve.
    // The same steer caps are enforced inside Improve/Optimize, so no candidate
    // can silently introduce a sharp corner.
    public static Vec[] RepairDirect(Vec[] current,Vehicle v,Vec[] marks,int degree,int subdivisions,IEnumerable<Vec[]> sameRoute,out string note){
        note=null;
        Vec[] poly=null;bool healthy=false;
        if(current!=null && current.Length>=2){
            poly=FixStartHook(current,v);
            double st,mx,gate;
            if(Evaluate(poly,v,marks,degree,subdivisions,out st,out mx,out gate)<double.MaxValue && st<=StartSteerLimit && mx<=RepairSteerLimit)healthy=true;
        }
        if(!healthy){
            Vec[] alt=null;
            if(sameRoute!=null)foreach(var p in sameRoute){if(p!=null && p.Length>=2){alt=p;break;}}
            if(alt!=null){poly=FixStartHook(alt,v);note="检测到原控制点解异常，已改用同路线内置样例控制点初始化；";}
            else{poly=null;note="已按必过点重建控制点；";}
        }
        if(poly==null || poly.Length<2){
            var seed=Seed(marks,v,Math.Max(marks.Length,current!=null?current.Length:60));
            poly=Improve(seed,v,marks,degree,subdivisions,200,()=>false,(i,e)=>{});
        }else{
            poly=Adapt(poly,v,marks,degree,subdivisions,200,()=>false,(i,e)=>{});
        }
        var verified=Solver.Run(poly,v,false,degree,subdivisions);
        double peak=verified.Max(row=>Math.Abs(row.Steer))*180/Math.PI;
        if(peak>RepairSteerLimit){
            if(current!=null && current.Length>=2){
                // Keep a runnable original rather than applying an unsuccessful repair.
                try{
                    Solver.Run(current,v,false,degree,subdivisions);
                    note=string.Format("自动修正未达标（候选最大转角 {0:F2}° > {1}°），已保留原控制点；",peak,RepairSteerLimit);
                    return current;
                }catch(ArgumentException){}
            }
            note=string.Format("已生成初始控制点，修正未达标（最大转角 {0:F2}° > {1}°）；",peak,RepairSteerLimit);
            return poly;
        }
        if(note==null)note="已按新必过点局部修正；";
        return poly;
    }
    public static Vec[] Seed(Vec[] marks,Vehicle v,int count){
        if(count<marks.Length || count>500)throw new ArgumentException("控制点数量须介于必过点数和 500 之间。");
        var guide=Solver.Route(marks);double[] s=new double[guide.Count];
        for(int i=1;i<guide.Count;i++)s[i]=s[i-1]+(guide[i]-guide[i-1]).Length;
        Vec[] points=new Vec[count];int j=1;
        for(int i=0;i<count;i++){
            double d=s[s.Length-1]*i/(count-1);
            while(j<s.Length-1 && s[j]<d)j++;
            var t=guide[j]-guide[j-1];var f=t*(1/t.Length);
            if(i==0)f=Vec.Polar(v.heading);
            var right=new Vec(f.Y,-f.X);
            points[i]=guide[j-1]+t*((d-s[j-1])/(s[j]-s[j-1]))-right*v.sensorX-f*v.sensorY;
        }
        return points;
    }
    // Keep the current control polygon and bend only near checkpoints it misses.
    // A full reseed moves every control point, so the visible route jumps even
    // when one checkpoint is added; here a control is inserted only where the
    // existing polygon has no handle, then the normal local correction runs.
    public static Vec[] Adapt(Vec[] start,Vehicle v,Vec[] marks,int degree,int subdivisions,int iterations,Func<bool> cancelled,Action<int,double> progress){
        if(start==null || start.Length<2)return Seed(marks,v,Math.Max(marks.Length,60));
        var pts=new List<Vec>(start);
        const double tolerance=2.0;
        foreach(var mark in marks){
            var rows=Solver.Run(pts.ToArray(),v,false,degree,subdivisions);
            int nearest=0;double distance=double.PositiveInfinity;
            for(int i=0;i<rows.Count;i++){
                double q=(rows[i].Sensor-mark).Length;
                if(q<distance){distance=q;nearest=i;}
            }
            if(distance<=tolerance)continue;
            Vec front=mark-(rows[nearest].Sensor-rows[nearest].Front);
            int segment;double parameter;double handle=NearestOnControls(pts,front,out segment,out parameter);
            double mean=0;
            for(int i=0;i+1<pts.Count;i++)mean+=(pts[i+1]-pts[i]).Length;
            mean/=Math.Max(1,pts.Count-1);
            // Small misses are left to Improve(); a handle is only needed when the
            // checkpoint is far from both the curve and the control polygon.
            if(distance<=Math.Max(20.0,0.5*mean))continue;
            if(handle<=0.5*mean)continue;
            if(pts.Count>=500)break;
            pts.Insert(Math.Max(1,Math.Min(pts.Count-1,segment+1)),front);
        }
        return Improve(pts.ToArray(),v,marks,degree,subdivisions,iterations,cancelled,progress);
    }
    static double NearestOnControls(IList<Vec> polygon,Vec point,out int segment,out double parameter){
        double best=double.PositiveInfinity;
        segment=0;parameter=0;
        for(int i=0;i+1<polygon.Count;i++){
            Vec edge=polygon[i+1]-polygon[i];
            double length=edge.Dot(edge);
            double t=length<1e-12?0:Math.Max(0,Math.Min(1,edge.Dot(point-polygon[i])/length));
            double q=(polygon[i]+edge*t-point).Length;
            if(q<best){best=q;segment=i;parameter=t;}
        }
        return best;
    }
    public static double Error(List<Row> rows,Vec[] marks,out Vec[] correction,out double[] where){
        // A repeated gate can be both the second and final checkpoint. Greedy
        // nearest-point assignment can consume the finish before the first lap.
        int n=rows.Count,m=marks.Length;
        var parent=new int[m,n];
        var prev=new double[n];
        for(int i=0;i<m;i++){
            var cost=new double[n];int best=0;
            for(int j=0;j<n;j++){
                if(prev[j]<prev[best])best=j;
                Vec delta=marks[i]-rows[j].Sensor;
                cost[j]=prev[best]+delta.Dot(delta);parent[i,j]=best;
            }
            prev=cost;
        }
        int at=Array.IndexOf(prev,prev.Min());
        var assigned=new int[m];
        for(int i=m-1;i>=0;i--){assigned[i]=at;at=parent[i,at];}
        where=new double[m];correction=new Vec[m];double total=0;
        for(int i=0;i<m;i++){
            int j=assigned[i];double best=double.PositiveInfinity;
            for(int k=Math.Max(0,j-1);k<=Math.Min(n-2,j);k++){
                Vec v=rows[k+1].Sensor-rows[k].Sensor,d=marks[i]-rows[k].Sensor;
                double lo=k<j?0.5:0,hi=k<j?1:0.5;
                if(i>0)lo=Math.Max(lo,where[i-1]-k);
                if(lo>hi)continue;
                double t=Math.Max(lo,Math.Min(hi,d.Dot(v)/Math.Max(1e-12,v.Dot(v))));
                Vec delta=d-v*t;double q=delta.Dot(delta);
                if(q<best){best=q;where[i]=k+t;correction[i]=delta;}
            }
            total+=best;
        }
        return Math.Sqrt(total/marks.Length);
    }
    public static Vec[] Improve(Vec[] start,Vehicle v,Vec[] marks,int degree,int subdivisions,int iterations,Func<bool> cancelled,Action<int,double> progress){
        var pts=(Vec[])start.Clone();var rows=Solver.Run(pts,v,false,degree,subdivisions);
        Vec[] delta;double[] where;double err=Error(rows,marks,out delta,out where);
        progress(0,err);
        for(int it=1;it<=iterations&&!cancelled();it++){
            var shift=new Vec[pts.Length];
            for(int k=1;k<pts.Length-1;k++){
                double sum=0;
                for(int m=0;m<marks.Length;m++){
                    double gap=k-where[m]/subdivisions;
                    double weight=Math.Exp(-gap*gap/(2*Math.Max(1,degree/5.0)));
                    shift[k]+=delta[m]*weight;sum+=weight;
                }
                shift[k]=shift[k]*(1/Math.Max(1,sum));
            }
            bool accepted=false;
            for(double step=1;step>=0.0625;step/=2){
                var trial=pts.Select((p,i)=>p+shift[i]*step).ToArray();
                try{
                    var next=Solver.Run(trial,v,false,degree,subdivisions);
                    if(StartSteerDeg(next)>StartSteerLimit)continue;
                    if(next.Max(r=>Math.Abs(r.Steer))*180/Math.PI>RepairSteerLimit)continue;
                    Vec[] dx;double[] ix;double nextErr=Error(next,marks,out dx,out ix);
                    if(nextErr<err-0.0001){pts=trial;delta=dx;where=ix;err=nextErr;accepted=true;break;}
                }catch(ArgumentException){ }
            }
            if(!accepted)break;
            progress(it,err);
        }
        return pts;
    }
}
}
