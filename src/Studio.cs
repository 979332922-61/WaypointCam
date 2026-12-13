using System;
using System.IO;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Web.Script.Serialization;
using System.Windows.Forms;

namespace CamStudio {
public class Sample { public string file; public Design design; }
public class Design {
    public double dh,i_total,c,d,r,driving_x,driving_y,sensor_x,sensor_y,vc_x,vc_y;
    public int route_mode,export_type,line_num,disturb_gap,disturb_index;
    public double xmin,xmax,ymin,ymax,smooth_rate;
    public string file_format,version;
    public bool regenerate_controls;
    public int requested_controls;
    public double[] weights;
    public double[][] optimal_gradient;public double study_rate,gradient_force;
    public double index1,index2,index3,index4,index5,index6,index7,index8,index9,index10,index11,index12;
    public int bezier_index,segments_num,car_type,train_times;
    public double f,driven_x,driven_y;
    public double map_x=6000,map_y=2000,body_length=250,body_width=200,body_offset_y=-18.5;
    public double[][] control_points,pathway_points;
}
public class Plot:Control {
    public Vec[] Replay; public int Frame=-1;public List<Row> Rows; public Vec[] Marks; public int Kind;
    public int WorkingRows=-1; // profile rows before the closure sector
    public bool RadiusPhase;   // switch the contour plot to radius vs phase
    public double MapX,MapY,BodyLength,BodyWidth,BodyOffsetY;
    bool hover; int hoverX,hoverY;
    float viewLeft,viewTop,viewRight,viewBottom;double viewScale,viewXmin,viewYmin;bool viewValid;
    static readonly Color FrontColor=Color.FromArgb(20,91,168);
    public Plot(int kind){ Kind=kind; Dock=DockStyle.Fill; DoubleBuffered=true; BackColor=Color.White; if(kind==0)Cursor=Cursors.Cross; }
    protected override void OnPaint(PaintEventArgs e){
        base.OnPaint(e); if(Rows==null||Width<180||Height<150)return;
        var graphics=e.Graphics; graphics.SmoothingMode=SmoothingMode.AntiAlias;
        if(Kind==2 && RadiusPhase){ PaintRadiusPhase(graphics); return; }
        if(Kind==3){ PaintPressure(graphics); return; }
        Func<Row,Vec> one=r=>Kind==0?r.Front:Kind==1?new Vec(r.FrontS,r.Steer*180/Math.PI):r.Pitch;
        var a=Rows.Select(one).ToArray();
        var b=Kind==1?new Vec[0]:Rows.Select(r=>Kind==0?r.Sensor:r.Cam).ToArray();
        var drive=Kind==0?Rows.Select(r=>r.Drive).ToArray():new Vec[0];
        var driven=Kind==0?Rows.Select(r=>r.Driven).ToArray():new Vec[0];
        var dots=Kind==0 && Marks!=null?Marks:new Vec[0];
        var extra=new List<Vec>();
        if(Kind==0 && BodyLength>0 && BodyWidth>0){
            foreach(var r in Rows){
                Vec f=r.Front-r.Rear;double fl=f.Length;if(fl<1e-9)continue;f=f*(1/fl);
                Vec right=new Vec(f.Y,-f.X);Vec c=r.Sensor+f*BodyOffsetY;
                extra.Add(c+f*(BodyLength/2)+right*(BodyWidth/2));
                extra.Add(c+f*(BodyLength/2)-right*(BodyWidth/2));
                extra.Add(c-f*(BodyLength/2)-right*(BodyWidth/2));
                extra.Add(c-f*(BodyLength/2)+right*(BodyWidth/2));
            }
        }
        var all=a.Concat(b).Concat(drive).Concat(driven).Concat(dots).Concat(extra).ToArray();
        bool mapView=Kind==0 && MapX>0 && MapY>0;
        double xmin=all.Min(p=>p.X),ymin=all.Min(p=>p.Y);
        double xmax=all.Max(p=>p.X),ymax=all.Max(p=>p.Y);
        if(mapView){
            xmin=Math.Min(0,xmin);ymin=Math.Min(0,ymin);
            xmax=Math.Max(MapX,xmax);ymax=Math.Max(MapY,ymax);
        }
        double dx=Math.Max(1,xmax-xmin),dy=Math.Max(1,ymax-ymin);
        float w=Width-86,h=Height-88;
        double sx=w/dx,sy=h/dy;
        if(Kind!=1)sx=sy=Math.Min(sx,sy);
        float left=52+(w-(float)(sx*dx))/2, bottom=Height-32-(h-(float)(sy*dy))/2;
        double plotW=sx*dx,plotH=sy*dy;
        viewLeft=left;viewBottom=bottom;viewTop=bottom-(float)plotH;viewRight=left+(float)plotW;
        viewScale=sx;viewXmin=xmin;viewYmin=ymin;viewValid=Kind==0;
        Func<Vec,PointF> pt=p=>new PointF(left+(float)((p.X-xmin)*sx),bottom-(float)((p.Y-ymin)*sy));
        var g=e.Graphics; g.SmoothingMode=SmoothingMode.AntiAlias;
        string title=Kind==0?"场地轨迹  /  mm":Kind==1?"前轮转角  /  °":"凸轮轮廓  /  mm";
        using(var heading=new Font(Font,FontStyle.Bold))g.DrawString(title,heading,Brushes.Black,12,7);
        if(Kind==1)g.DrawString("横轴为前轮路程（mm）",Font,Brushes.DimGray,12,25);
        else{
            string first=Kind==0?"前轮":"理论",second=Kind==0?"传感器":"实际";
            using(var fb=new SolidBrush(FrontColor))g.FillRectangle(fb,12,32,15,3);g.DrawString(first,Font,Brushes.DimGray,30,24);
            g.FillRectangle(Brushes.DarkOrange,77,32,15,3);g.DrawString(second,Font,Brushes.DimGray,95,24);
            if(Kind==0 && Width>230)g.DrawString("○ 必过点",Font,Brushes.SeaGreen,166,24);
            if(Kind==0 && Width>430)g.DrawString("前轮色：≤5°蓝  5–15°橙  >15°红    ·    主动轮黑    ·    从动轮灰虚线    ·    绿/红框=车体包络",Font,Brushes.DimGray,12,43);
            if(Kind==2 && Width>300)g.DrawString("灰虚线 = 闭合段（不对应路线）",Font,Brushes.DimGray,166,24);
        }
        for(int i=0;i<=4;i++){
            double x=xmin+dx*i/4,y=ymin+dy*i/4;
            PointF q=pt(new Vec(x,y));
            g.DrawLine(Pens.Gainsboro,q.X,pt(new Vec(xmin,ymin+dy)).Y,q.X,bottom);
            g.DrawLine(Pens.Gainsboro,left,q.Y,pt(new Vec(xmin+dx,ymin)).X,q.Y);
            g.DrawString(x.ToString("0.#"),Font,Brushes.DimGray,q.X-10,bottom+5);
            g.DrawString(y.ToString("0.#"),Font,Brushes.DimGray,3,q.Y-8);
        }
        if(mapView){
            PointF p0=pt(new Vec(0,0)),p1=pt(new Vec(MapX,MapY));
            using(var pen=new Pen(Color.SlateGray,1.2f)){pen.DashStyle=DashStyle.Dash;g.DrawRectangle(pen,p0.X,p1.Y,p1.X-p0.X,p0.Y-p1.Y);}
            g.DrawString("地图 "+MapX.ToString("0")+"×"+MapY.ToString("0")+" mm",Font,Brushes.SlateGray,p0.X+4,Math.Max(12,p1.Y+2));
        }
        if(Kind==0){
            if(driven.Length>1){using(var pen=new Pen(Color.Silver,1.2f)){pen.DashStyle=DashStyle.Dash;g.DrawLines(pen,driven.Select(pt).ToArray());}}
            if(drive.Length>1)using(var pen=new Pen(Color.Black,1.3f))g.DrawLines(pen,drive.Select(pt).ToArray());
            if(b.Length>1)using(var pen=new Pen(Color.DarkOrange,1.5f))g.DrawLines(pen,b.Select(pt).ToArray());
            for(int i=0;i+1<a.Length;i++){
                double deg=Math.Max(Math.Abs(Rows[i].Steer),Math.Abs(Rows[i+1].Steer))*180/Math.PI;
                Color color=deg>15?Color.Firebrick:deg>5?Color.DarkOrange:FrontColor;
                using(var pen=new Pen(color,2))g.DrawLine(pen,pt(a[i]),pt(a[i+1]));
            }
            int im=0;double mx=0;
            for(int i=0;i<Rows.Count;i++){double q=Math.Abs(Rows[i].Steer);if(q>mx){mx=q;im=i;}}
            var mp=pt(a[im]);using(var pen=new Pen(Color.Firebrick,1.6f))g.DrawEllipse(pen,mp.X-6,mp.Y-6,12,12);
            string mark="最大δ "+(mx*180/Math.PI).ToString("0.0")+"°";var ms=g.MeasureString(mark,Font);
            float mx0=Math.Max(12,Math.Min(Width-ms.Width-4,mp.X+8)),my0=Math.Max(12,Math.Min(Height-ms.Height-4,mp.Y+8));
            g.FillRectangle(Brushes.White,mx0-2,my0-1,ms.Width+4,ms.Height+2);
            g.DrawString(mark,Font,Brushes.Firebrick,mx0,my0);
        }else if(Kind==2){
            int work=WorkingRows>0&&WorkingRows<=Rows.Count?WorkingRows:Rows.Count;
            if(work>1)using(var pen=new Pen(FrontColor,2))g.DrawLines(pen,a.Take(work).Select(pt).ToArray());
            if(work>1)using(var pen=new Pen(Color.DarkOrange,1.5f))g.DrawLines(pen,b.Take(work).Select(pt).ToArray());
            if(work<Rows.Count){
                using(var pen=new Pen(Color.Gray,1.4f)){pen.DashStyle=DashStyle.Dash;
                    g.DrawLines(pen,a.Skip(work-1).Select(pt).ToArray());
                    g.DrawLines(pen,b.Skip(work-1).Select(pt).ToArray());
                }
            }
        }else{
            if(b.Length>1)using(var pen=new Pen(Color.DarkOrange,1.5f))g.DrawLines(pen,b.Select(pt).ToArray());
            using(var pen=new Pen(FrontColor,2))g.DrawLines(pen,a.Select(pt).ToArray());
        }
        if(Kind==0 && Replay!=null && Replay.Length>1){
            using(var pen=new Pen(Color.SeaGreen,1.4f)){pen.DashStyle=DashStyle.Dash;g.DrawLines(pen,Replay.Select(pt).ToArray());}
        }
        if(Kind==0 && mapView && Frame>=0 && Frame<Rows.Count && BodyLength>0 && BodyWidth>0){
            var r=Rows[Frame];Vec f=r.Front-r.Rear;double fl=f.Length;
            if(fl>1e-9){
                f=f*(1/fl);Vec right=new Vec(f.Y,-f.X);Vec c=r.Sensor+f*BodyOffsetY;
                Vec[] corners={
                    c+f*(BodyLength/2)+right*(BodyWidth/2),
                    c+f*(BodyLength/2)-right*(BodyWidth/2),
                    c-f*(BodyLength/2)-right*(BodyWidth/2),
                    c-f*(BodyLength/2)+right*(BodyWidth/2)
                };
                double ex=BodyLength/2*Math.Abs(f.X)+BodyWidth/2*Math.Abs(f.Y);
                double ey=BodyLength/2*Math.Abs(f.Y)+BodyWidth/2*Math.Abs(f.X);
                bool outb=c.X-ex<0||c.X+ex>MapX||c.Y-ey<0||c.Y+ey>MapY;
                using(var pen=new Pen(outb?Color.Firebrick:Color.SeaGreen,1.5f))g.DrawPolygon(pen,corners.Select(pt).ToArray());
            }
        }
        if(Kind==0 && Frame>=0 && Frame<Rows.Count){
            var q=Rows[Frame];g.DrawLine(Pens.DarkGreen,pt(q.Drive),pt(q.Driven));g.DrawLine(Pens.DarkGreen,pt(q.Rear),pt(q.Front));
            var pos=pt(q.Front);g.FillEllipse(Brushes.DarkGreen,pos.X-5,pos.Y-5,10,10);
        }
        if(Kind!=0 && Frame>=0 && Frame<Rows.Count){
            var pos=pt(Kind==2?Rows[Frame].Cam:a[Frame]);g.FillEllipse(Brushes.DarkGreen,pos.X-4,pos.Y-4,8,8);
        }
        foreach(var p in dots){var q=pt(p);g.DrawEllipse(Pens.SeaGreen,q.X-4,q.Y-4,8,8);}
        if(Kind==0 && hover && viewValid && hoverX>=viewLeft && hoverX<=viewRight && hoverY>=viewTop && hoverY<=viewBottom){
            double mx=viewXmin+(hoverX-viewLeft)/viewScale;
            double my=viewYmin+(viewBottom-hoverY)/viewScale;
            using(var pen=new Pen(Color.DimGray,1)){pen.DashStyle=DashStyle.Dot;
                g.DrawLine(pen,hoverX,viewTop,hoverX,viewBottom);
                g.DrawLine(pen,viewLeft,hoverY,viewRight,hoverY);
            }
            string label="X "+mx.ToString("0.0")+"   Y "+my.ToString("0.0");
            var ms=g.MeasureString(label,Font);
            float lx=Math.Max(12,Math.Min(Width-ms.Width-4,hoverX+8));
            float ly=Math.Max(12,Math.Min(Height-ms.Height-4,hoverY+8));
            g.FillRectangle(Brushes.White,lx-2,ly-1,ms.Width+4,ms.Height+2);
            g.DrawString(label,Font,Brushes.Black,lx,ly);
        }
    }
    protected override void OnMouseMove(MouseEventArgs e){
        base.OnMouseMove(e);
        if(Kind==0){hover=true;hoverX=e.X;hoverY=e.Y;Invalidate();}
    }
    protected override void OnMouseLeave(EventArgs e){
        base.OnMouseLeave(e);
        if(Kind==0 && hover){hover=false;Invalidate();}
    }
    void PaintRadiusPhase(Graphics g){
        int n=Rows.Count,work=WorkingRows>0&&WorkingRows<=n?WorkingRows:n;
        double ymin=double.PositiveInfinity,ymax=double.NegativeInfinity;
        for(int i=0;i<n;i++){
            double rp=Rows[i].Pitch.Length,rc=Rows[i].Cam.Length;
            if(rp<ymin)ymin=rp;if(rp>ymax)ymax=rp;
            if(rc>1e-9){if(rc<ymin)ymin=rc;if(rc>ymax)ymax=rc;}
        }
        if(!(ymax>ymin)){ymin-=1;ymax+=1;}
        double pad=Math.Max(0.5,(ymax-ymin)*0.08);ymin-=pad;ymax+=pad;
        float w=Width-86,h=Height-88,left=52,bottom=Height-32;
        Func<double,double,PointF> pt=(deg,r)=>new PointF(left+(float)(Math.Max(0,Math.Min(360,deg))/360.0*w),bottom-(float)((r-ymin)/(ymax-ymin)*h));
        using(var heading=new Font(Font,FontStyle.Bold))g.DrawString("半径（mm）与凸轮轴相位（°）",heading,Brushes.Black,12,7);
        using(var fb=new SolidBrush(FrontColor))g.FillRectangle(fb,12,32,15,3);
        g.DrawString("理论",Font,Brushes.DimGray,30,24);
        g.FillRectangle(Brushes.DarkOrange,77,32,15,3);g.DrawString("实际",Font,Brushes.DimGray,95,24);
        g.DrawString("灰虚线 = 闭合段",Font,Brushes.DimGray,166,24);
        for(int i=0;i<=4;i++){
            double deg=90.0*i;PointF q=pt(deg,ymin);
            g.DrawLine(Pens.Gainsboro,q.X,pt(0,ymax).Y,q.X,bottom);
            g.DrawString(deg.ToString("0"),Font,Brushes.DimGray,q.X-8,bottom+5);
            double r=ymin+(ymax-ymin)*i/4;PointF p=pt(0,r);
            g.DrawLine(Pens.Gainsboro,left,p.Y,pt(360,ymin).X,p.Y);
            g.DrawString(r.ToString("0.#"),Font,Brushes.DimGray,3,p.Y-8);
        }
        double endDeg=Rows[work-1].Phase*180/Math.PI;
        using(var pen=new Pen(Color.DimGray,1)){pen.DashStyle=DashStyle.Dash;PointF q=pt(endDeg,ymin);g.DrawLine(pen,q.X,pt(0,ymax).Y,q.X,bottom);}
        g.DrawString("行驶终点",Font,Brushes.DimGray,pt(endDeg,ymax).X+3,pt(0,ymax).Y+2);
        Func<int,int,Func<Row,double>,PointF[]> points=(from,to,get)=>Rows.Skip(from).Take(Math.Max(0,to-from)).Select(r=>pt(r.Phase*180/Math.PI,get(r))).ToArray();
        var pitch=points(0,work,r=>r.Pitch.Length);
        var cam=points(0,work,r=>r.Cam.Length);
        if(pitch.Length>1)using(var pen=new Pen(FrontColor,2))g.DrawLines(pen,pitch);
        if(cam.Length>1)using(var pen=new Pen(Color.DarkOrange,1.5f))g.DrawLines(pen,cam);
        if(work<n){
            var pc=points(work-1,n,r=>r.Pitch.Length);var cc=points(work-1,n,r=>r.Cam.Length);
            using(var pen=new Pen(Color.Gray,1.4f)){pen.DashStyle=DashStyle.Dash;
                if(pc.Length>1)g.DrawLines(pen,pc);
                if(cc.Length>1)g.DrawLines(pen,cc);
            }
        }
        int f=Frame>=0&&Frame<n?Frame:0;
        var mp=pt(Rows[f].Phase*180/Math.PI,Rows[f].Pitch.Length);
        g.FillEllipse(Brushes.DarkGreen,mp.X-4,mp.Y-4,8,8);
    }
    // Pressure angle of the pitch curve against cam phase:
    // tan(alpha) = |d(rho)/d(phi)| / rho, computed from each pitch segment
    // exactly like Quality.Evaluate's 12th metric.
    void PaintPressure(Graphics g){
        int n=Rows.Count;
        if(n<2)return;
        int work=WorkingRows>0&&WorkingRows<=n?WorkingRows:n;
        int segs=n-1;
        var alpha=new double[segs];var deg=new double[segs];
        double maxA=0;int maxI=0;
        for(int i=0;i<segs;i++){
            Vec t=Rows[i+1].Pitch-Rows[i].Pitch;
            Vec radial=Vec.Polar((Rows[i].Phase+Rows[i+1].Phase)/2);
            double a=Math.Atan2(Math.Abs(t.Dot(radial)),Math.Abs(radial.X*t.Y-radial.Y*t.X))*180/Math.PI;
            alpha[i]=a;deg[i]=(Rows[i].Phase+Rows[i+1].Phase)*90/Math.PI;
            if(a>maxA){maxA=a;maxI=i;}
        }
        double ymax=Math.Max(50,Math.Ceiling(maxA*1.1/5)*5);
        if(ymax<60)ymax=60;
        float w=Width-86,h=Height-88,left=52,bottom=Height-32;
        Func<double,double,PointF> pt=(phi,a)=>new PointF(left+(float)(Math.Max(0,Math.Min(360,phi))/360.0*w),bottom-(float)(a/ymax*h));
        using(var heading=new Font(Font,FontStyle.Bold))g.DrawString("凸轮压力角 / °（随相位）",heading,Brushes.Black,12,7);
        using(var fb=new SolidBrush(FrontColor))g.FillRectangle(fb,12,32,15,3);
        g.DrawString("节曲线压力角",Font,Brushes.DimGray,30,24);
        g.DrawString("灰虚线 = 闭合段",Font,Brushes.DimGray,160,24);
        for(int i=0;i<=4;i++){
            double phi=90.0*i;PointF q=pt(phi,0);
            g.DrawLine(Pens.Gainsboro,q.X,pt(0,ymax).Y,q.X,bottom);
            g.DrawString(phi.ToString("0"),Font,Brushes.DimGray,q.X-8,bottom+5);
            double a=ymax*i/4;PointF p=pt(0,a);
            g.DrawLine(Pens.Gainsboro,left,p.Y,pt(360,0).X,p.Y);
            g.DrawString(a.ToString("0"),Font,Brushes.DimGray,3,p.Y-8);
        }
        foreach(var th in new[]{30.0,45.0}){
            if(th>ymax)continue;
            using(var pen=new Pen(th>=45?Color.Firebrick:Color.DarkOrange,1)){pen.DashStyle=DashStyle.Dash;PointF q=pt(0,th);g.DrawLine(pen,left,q.Y,pt(360,th).X,q.Y);}
            g.DrawString(th>=45?"45° 硬限":"30° 警告",Font,Brushes.DimGray,left+3,pt(0,th).Y-15);
        }
        int workSeg=Math.Max(1,Math.Min(segs,work-1));
        var workPts=new List<PointF>();var closePts=new List<PointF>();
        for(int i=0;i<segs;i++){
            var p=pt(deg[i],alpha[i]);
            if(i<workSeg)workPts.Add(p);else closePts.Add(p);
        }
        if(workPts.Count>1)using(var pen=new Pen(FrontColor,2))g.DrawLines(pen,workPts.ToArray());
        if(closePts.Count>0){
            if(workPts.Count>0)closePts.Insert(0,workPts[workPts.Count-1]);
            using(var pen=new Pen(Color.Gray,1.4f)){pen.DashStyle=DashStyle.Dash;if(closePts.Count>1)g.DrawLines(pen,closePts.ToArray());}
        }
        var mp=pt(deg[maxI],maxA);using(var pen=new Pen(Color.Firebrick,1.6f))g.DrawEllipse(pen,mp.X-6,mp.Y-6,12,12);
        string mark="最大 "+maxA.ToString("F1")+"° @ "+deg[maxI].ToString("F0")+"°";
        var ms=g.MeasureString(mark,Font);
        float mx=Math.Max(12,Math.Min(Width-ms.Width-4,mp.X+8)),my=Math.Max(12,Math.Min(Height-ms.Height-4,mp.Y+8));
        g.FillRectangle(Brushes.White,mx-2,my-1,ms.Width+4,ms.Height+2);
        g.DrawString(mark,Font,Brushes.Firebrick,mx,my);
        int f=Frame>=0&&Frame<segs?Frame:(Frame>=segs?segs-1:0);
        var fp=pt(deg[f],alpha[f]);g.FillEllipse(Brushes.DarkGreen,fp.X-4,fp.Y-4,8,8);
    }
}

public class Studio:Form {
    readonly ComboBox sample=new ComboBox(), mode=new ComboBox(), mechanism=new ComboBox();
    readonly CoordinateGrid points=new CoordinateGrid();
    readonly ComboBox pointSet=new ComboBox();
    readonly TabControl parameterTabs=new TabControl{Dock=DockStyle.Fill};
    readonly NumericUpDown countBox=new NumericUpDown{Minimum=2,Maximum=500,Value=60};
    bool showingControls, seedNeeded, seedFromScratch;
    readonly List<TextBox> numbers=new List<TextBox>();
    readonly Plot[] plots={new Plot(0),new Plot(1),new Plot(2)};
    readonly Plot pressurePlot=new Plot(3);
    readonly Label status=new Label(); readonly Button save=new Button();
    readonly List<Sample> samples;
    readonly ComboBox objective=new ComboBox();
    readonly NumericUpDown[] weights=new NumericUpDown[12];
    readonly Label[] metrics=new Label[12];

    Vec[] replay;TrainingState memory=new TrainingState();
    
    readonly ComboBox format=new ComboBox();
    readonly ComboBox dataset=new ComboBox();
    readonly TableLayoutPanel board=new TableLayoutPanel();
    bool? lastWide;
    readonly TrackBar cursor=new TrackBar();
    readonly CheckBox radiusView=new CheckBox{Text="半径与相位",AutoSize=true,Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleLeft};
    readonly Timer playback=new Timer{Interval=40};
    readonly Button train=new Button(), animate=new Button();
    readonly NumericUpDown iterations=new NumericUpDown{Minimum=1,Maximum=3000,Value=300,Width=74};
    List<Row> profile; Vehicle vehicle; Vec[] controls; string profileError; bool training, stop;
    List<Row> result;
    Vec[] marks;
    bool loading;
    static readonly CultureInfo inv=CultureInfo.InvariantCulture;
    static readonly string memoryFile=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ApplicationData),"WaypointCam","last.json");
    public static Sample[] LoadCases(){
        using(var reader=new StreamReader(Assembly.GetExecutingAssembly().GetManifestResourceStream("samples.json"))){
            var list=new JavaScriptSerializer().Deserialize<Sample[]>(reader.ReadToEnd()).ToList();
            var zhe=list.FirstOrDefault(s=>s.file.Contains("浙江"));
            if(zhe!=null && !list.Any(s=>s.file.Contains("示例车"))){
                var ser=new JavaScriptSerializer();
                var d=ser.Deserialize<Design>(ser.Serialize(zhe.design));
                d.dh=100;d.i_total=52;d.c=26;d.d=100;d.r=1.5;
                d.driving_x=-61.5;d.driving_y=-145;d.sensor_x=16.5;d.sensor_y=-60;
                d.driven_x=95.35;d.driven_y=-145;d.vc_x=0;d.vc_y=1;d.f=3;
                d.car_type=1;d.train_times=1000;d.bezier_index=20;d.segments_num=64;
                d.study_rate=0.5;d.gradient_force=2;d.optimal_gradient=null;d.regenerate_controls=false;
                d.requested_controls=60;d.weights=new[]{10.0,2,8,7,6,5,5,8,5,5,5,10};
                for(int i=0;i<12;i++)typeof(Design).GetField("index"+(i+1)).SetValue(d,d.weights[i]);
                list.Insert(0,new Sample{file="示例车.json",design=d});
            }
            return list.ToArray();
        }
    }
    static Vec[] Vectors(double[][] a){return a.Select(p=>new Vec(p[0],p[1])).ToArray();}
    static void Combo(ComboBox box){box.DropDownStyle=ComboBoxStyle.DropDownList;box.Width=245;}
    public Studio(){
        Text="径引凸轮设计工作台 · WaypointCam"; Size=new Size(1220,830); MinimumSize=new Size(1000,650);
        Font=new Font("Microsoft YaHei UI",9); AutoScaleMode=AutoScaleMode.Dpi;
        var split=new SplitContainer{Dock=DockStyle.Fill,FixedPanel=FixedPanel.Panel1,Width=1100,Panel1MinSize=305,SplitterDistance=320};
        Controls.Add(split);

        split.Panel1.Controls.Add(parameterTabs);
        Func<string,FlowLayoutPanel> section=name=>{
            var page=new TabPage(name);
            var panel=new FlowLayoutPanel{Dock=DockStyle.Fill,AutoScroll=true,FlowDirection=FlowDirection.TopDown,WrapContents=false,Padding=new Padding(7)};
            page.Controls.Add(panel);parameterTabs.TabPages.Add(page);return panel;
        };
        var vehiclePage=section("车辆");
        var routePage=section("路线");var trainingPage=section("优化");var side=vehiclePage;
        Action<string> label=t=>side.Controls.Add(new Label{AutoSize=true,Text=t,Margin=new Padding(3,8,3,2)});
        side=routePage;label("设计样例");Combo(sample);side.Controls.Add(sample);
        label("编辑点集");Combo(pointSet);pointSet.Items.AddRange(new[]{"必过点（传感器）","控制点（前轮）"});pointSet.SelectedIndex=0;side.Controls.Add(pointSet);
        routePage.Controls.Add(points);
        var rowTools=new FlowLayoutPanel{AutoSize=true,WrapContents=false};
        var insert=new Button{Text="插入行"};var remove=new Button{Text="删除行"};
        insert.Click+=(o,e)=>{int i=points.CurrentCell==null?points.Rows.Count-1:points.CurrentCell.RowIndex;
            if(points.Rows.Count<=500){points.Rows.Insert(i,1);points.CurrentCell=points.Rows[i].Cells[0];points.BeginEdit(true);}};
        remove.Click+=(o,e)=>{var indexes=points.SelectedCells.Cast<DataGridViewCell>().Select(c=>c.RowIndex).Distinct().OrderByDescending(i=>i).ToArray();
            foreach(int i in indexes)if(!points.Rows[i].IsNewRow)points.Rows.RemoveAt(i);};
        rowTools.Controls.Add(insert);rowTools.Controls.Add(remove);routePage.Controls.Add(rowTools);
        side=trainingPage;label("计算方法");Combo(mode);mode.Items.AddRange(new[]{"前轮控制点 · 贝塞尔融合","传感器必过点 · 插值","前轮控制点 · 旧版插值"});mode.SelectedIndex=0;side.Controls.Add(mode);
        label("创建时的控制点数");side.Controls.Add(countBox);
        side=vehiclePage;label("转向机构");Combo(mechanism);mechanism.Items.AddRange(new[]{"1  平推","2  齿条","3  周转","4  顶球","5  斜推"});mechanism.SelectedIndex=0;side.Controls.Add(mechanism);
        string[] names={"主动轮直径 mm","传动比（轮转数 / 凸轮转数）","机构系数 c（mm）","基圆直径 mm","推杆半径 mm","前后轴距 mm","主动轮横坐标 mm","传感器横坐标 mm","传感器纵坐标 mm","发车角 °（从场地 +X 逆时针）","贝塞尔阶数（融合模式）","每段采样数（融合模式）","凸轮厚度 mm","从动轮横坐标 mm","从动轮纵坐标 mm","综合优化学习率（0–1）","综合优化扰动幅度 mm","地图长度 X mm","地图宽度 Y mm","车体最大长度 mm","车体最大宽度 mm","车体中心相对传感器 Y 偏移 mm"};
        for(int field=0;field<names.Length;field++){
            string name=names[field];side=field>=15||field==10||field==11?trainingPage:vehiclePage;
            var line=new FlowLayoutPanel{AutoSize=true,WrapContents=false,Margin=Padding.Empty};
            line.Controls.Add(new Label{Text=name,Width=210,Height=23,TextAlign=ContentAlignment.MiddleLeft});
            var box=new TextBox{Width=76}; numbers.Add(box);line.Controls.Add(box);side.Controls.Add(line);
            box.TextChanged+=(s,e)=>Dirty();
        }
        side=routePage;
        var actions=new FlowLayoutPanel{AutoSize=true,WrapContents=false};
        var run=new Button{Text="计算",Width=74,Height=32};save.Text="导出 CSV";save.Width=89;save.Height=32;
        var more=new FlowLayoutPanel{AutoSize=true,WrapContents=false};
        var load=new Button{Text="打开设计"};var project=new Button{Text="保存设计"};var create=new Button{Text="按必过点创建",Width=100};
        more.Controls.Add(load);more.Controls.Add(project);more.Controls.Add(create);side.Controls.Add(more);
        side=trainingPage;label("训练次数");side.Controls.Add(iterations);
        
        train.Text="AI 设计";train.Width=82;train.Height=32;animate.Text="动画";
        label("优化目标");Combo(objective);objective.Items.AddRange(new[]{"按顺序减小打卡误差","综合优化 · 12 项权重"});objective.SelectedIndex=1;side.Controls.Add(objective);
        var simulate=new Button{Text="从理论凸轮回算路线",Width=180};
        simulate.Click+=(o,e)=>ReplayCurrent();routePage.Controls.Add(simulate);
        var fine=new Button{Text="加密至 64 点/段并回算",Width=180};
        fine.Click+=(o,e)=>{
            if(mode.SelectedIndex!=0){MessageBox.Show("加密回算用于贝塞尔控制点路线。");return;}
            numbers[11].Text="64";Compute();ReplayCurrent();
        };
        routePage.Controls.Add(fine);
        var footer=new FlowLayoutPanel{Dock=DockStyle.Bottom,Height=205,Padding=new Padding(7),FlowDirection=FlowDirection.TopDown,WrapContents=false,BackColor=Color.WhiteSmoke};
        split.Panel1.Controls.Add(footer);parameterTabs.BringToFront();side=footer;
        label("导出内容");Combo(dataset);dataset.Items.AddRange(new[]{"完整行程 CSV","1  打卡点","2  控制点","3  前轮","4  后轴参考点","5  主动轮","6  从动轮","7  传感器","8  前轮转角（路程,度）","9  理论凸轮","10  实际凸轮"});dataset.SelectedIndex=10;side.Controls.Add(dataset);
        var formatRow=new FlowLayoutPanel{AutoSize=true,WrapContents=false};
        formatRow.Controls.Add(new Label{Text="格式",AutoSize=true,Margin=new Padding(3,6,3,2)});
        Combo(format);format.Width=198;formatRow.Controls.Add(format);side.Controls.Add(formatRow);
        side.Controls.Add(new Label{Text="完整闭合凸轮曲线请选「9 理论凸轮 / 10 实际凸轮」（含闭合段）；「完整行程 CSV」只含路线。",AutoSize=true,ForeColor=Color.DimGray});
        dataset.SelectedIndexChanged+=(o,e)=>SetFormats(format.Text);
        SetFormats("scr_spline");save.Text="导出数据";
        load.Click+=(o,e)=>OpenProject();project.Click+=(o,e)=>SaveProject();create.Click+=(o,e)=>CreateControls();train.Click+=(o,e)=>Train();animate.Click+=(o,e)=>{if(result!=null)playback.Enabled=!playback.Enabled;};
        playback.Tick+=(o,e)=>{if(result!=null)cursor.Value=(cursor.Value+3)%(cursor.Maximum+1);};
        FormClosing+=(o,e)=>{if(training){stop=true;e.Cancel=true;}else{playback.Stop();SaveMemory();}};
        actions.Controls.Add(train);actions.Controls.Add(run);actions.Controls.Add(save);side.Controls.Add(actions);
        status.Dock=DockStyle.Bottom; status.Height=118;status.Padding=new Padding(8);split.Panel2.Controls.Add(status);
        var tabs=new TabControl{Dock=DockStyle.Fill};split.Panel2.Controls.Add(tabs); tabs.BringToFront();
        var overview=new TabPage("设计总览");
        board.Dock=DockStyle.Fill;board.ColumnCount=2;board.RowCount=2;board.Padding=new Padding(4);board.BackColor=Color.FromArgb(229,234,238);
        board.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,59));board.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,41));
        board.RowStyles.Add(new RowStyle(SizeType.Percent,67));board.RowStyles.Add(new RowStyle(SizeType.Percent,33));
        board.Controls.Add(plots[0],0,0);board.Controls.Add(plots[1],0,1);board.Controls.Add(plots[2],1,0);board.SetRowSpan(plots[2],2);
        overview.Controls.Add(board);tabs.TabPages.Add(overview);
        var transport=new TableLayoutPanel{Dock=DockStyle.Bottom,Height=37,ColumnCount=3,Padding=new Padding(5,1,5,1)};
        transport.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,85));transport.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));transport.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,105));
        transport.Controls.Add(animate,0,0);transport.Controls.Add(cursor,1,0);transport.Controls.Add(radiusView,2,0);
        cursor.Dock=DockStyle.Fill;cursor.TickStyle=TickStyle.None;cursor.Minimum=0;cursor.Maximum=1000;
        cursor.ValueChanged+=(o,e)=>ShowFrame();
        radiusView.CheckedChanged+=(o,e)=>{plots[2].RadiusPhase=radiusView.Checked;plots[2].Invalidate();};
        overview.Controls.Add(transport);board.BringToFront();
        var qualityPage=new TabPage("评价与优化权重");var grid=new TableLayoutPanel{Dock=DockStyle.Fill,ColumnCount=3,AutoScroll=true};
        grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,40));grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,30));grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,30));
        string[] units={"mm","mm²","mm","rad","rad","rad/mm","rad/mm²","1/mm","mm","处","rad","rad"};
        foreach(var h in new[]{"评价指标","独立版计算值","综合优化权重"})grid.Controls.Add(new Label{Text=h,AutoSize=true});
        for(int i=0;i<12;i++){
            grid.Controls.Add(new Label{Text=Quality.Names[i]+"  ("+units[i]+")",AutoSize=true});
            metrics[i]=new Label{Text="—",AutoSize=true};grid.Controls.Add(metrics[i]);
            weights[i]=new NumericUpDown{Minimum=0,Maximum=100,DecimalPlaces=1,Width=88};grid.Controls.Add(weights[i]);
        }
        qualityPage.Controls.Add(grid);tabs.TabPages.Add(qualityPage);
        var pressurePage=new TabPage("压力角");
        pressurePage.Controls.Add(pressurePlot);
        tabs.TabPages.Add(pressurePage);
        samples=LoadCases().ToList();
        var remembered=ReadMemory();
        if(remembered!=null)samples.Insert(0,new Sample{file="上次设计.json",design=remembered});
        foreach(var x in samples)sample.Items.Add(Path.GetFileNameWithoutExtension(x.file));
        sample.SelectedIndexChanged+=(s,e)=>LoadSample();
        pointSet.SelectedIndexChanged+=(o,e)=>{
            if(loading)return;
            try{CommitTable();}catch(Exception ex){loading=true;pointSet.SelectedIndex=showingControls?1:0;loading=false;MessageBox.Show(ex.Message);return;}
            showingControls=pointSet.SelectedIndex==1;RefreshTable();
        };
        mode.SelectedIndexChanged+=(o,e)=>{if(!loading)Compute();};
        points.Edited+=()=>{if(!loading){memory.Gradient=null;Dirty();}};
        parameterTabs.SelectedTab=routePage.Parent as TabPage;
        mechanism.SelectedIndexChanged+=(s,e)=>Dirty();
        run.Click+=(s,e)=>Compute();save.Click+=(s,e)=>Save();
        int preferred=remembered!=null?0:samples.FindIndex(s=>s.file.Contains("示例车"));
        if(preferred<0)preferred=samples.FindIndex(s=>s.file.Contains("浙江"));
        sample.SelectedIndex=preferred>=0?preferred:0;
    }
    void ArrangePlots(){
        double width=result.Max(r=>r.Front.X)-result.Min(r=>r.Front.X);
        double height=result.Max(r=>r.Front.Y)-result.Min(r=>r.Front.Y);
        bool wide=width>height*1.8;
        if(lastWide==wide)return;
        board.SuspendLayout();board.Controls.Clear();
        board.SetColumnSpan(plots[0],wide?2:1);board.SetRowSpan(plots[0],wide?1:2);
        board.SetRowSpan(plots[2],1);
        board.Controls.Add(plots[0],0,0);board.Controls.Add(plots[1],wide?0:1,wide?1:0);board.Controls.Add(plots[2],1,1);
        board.RowStyles[0].Height=wide?46:34;board.RowStyles[1].Height=wide?54:66;
        lastWide=wide;board.ResumeLayout();
    }
    void ShowFrame(){
        if(result==null)return;
        int i=(int)Math.Round((result.Count-1)*cursor.Value/(double)cursor.Maximum);
        foreach(var p in plots){p.Frame=i;p.Invalidate();}
        pressurePlot.Frame=i;pressurePlot.Invalidate();
    }
    void Dirty(){
        if(loading)return; playback.Stop();plots[0].Frame=-1;result=null;profile=null;replay=null;plots[0].Replay=null;save.Enabled=false;foreach(var label in metrics)if(label!=null)label.Text="—";
        foreach(var p in plots){p.Rows=null;p.Frame=-1;p.Invalidate();}
        pressurePlot.Rows=null;pressurePlot.Frame=-1;pressurePlot.Invalidate();
        status.Text="输入已变更。点击「计算」更新结果。";
    }
    void LoadPoints(){
        var d=samples[sample.SelectedIndex].design;
        marks=Vectors(d.pathway_points);controls=Vectors(d.control_points);
        seedNeeded=d.regenerate_controls;seedFromScratch=seedNeeded;showingControls=false;pointSet.SelectedIndex=0;
        countBox.Value=d.requested_controls>=countBox.Minimum && d.requested_controls<=countBox.Maximum?d.requested_controls:controls.Length;
        RefreshTable();
    }
    void RefreshTable(){points.Display(showingControls?controls:marks);}
    void CommitTable(){
        var current=points.Read();
        if(showingControls){
            if(!controls.SequenceEqual(current)){controls=current;seedNeeded=false;countBox.Value=current.Length;}
        }else if(!marks.SequenceEqual(current)){marks=current;seedNeeded=true;seedFromScratch=false;}
    }
    // Control polygons of embedded samples whose checkpoints match the current
    // route (same count, every point within 5 mm). Used as extra repair
    // candidates when the current polygon sits in a pathological basin.
    IEnumerable<Vec[]> RescuePolygons(){
        if(marks==null)return Enumerable.Empty<Vec[]>();
        var found=new List<Vec[]>();
        var selected=sample.SelectedIndex>=0 && sample.SelectedIndex<samples.Count?samples[sample.SelectedIndex]:null;
        foreach(var s in samples){
            if(ReferenceEquals(s,selected))continue; // never re-use the pathological saved design itself
            var d=s.design;
            if(d.control_points==null || d.pathway_points==null || d.pathway_points.Length!=marks.Length)continue;
            bool match=true;
            for(int i=0;i<marks.Length;i++){
                var p=d.pathway_points[i];
                if(p==null || p.Length!=2 || (new Vec(p[0],p[1])-marks[i]).Length>5){match=false;break;}
            }
            if(!match)continue;
            var poly=d.control_points.Where(p=>p!=null && p.Length==2).Select(p=>new Vec(p[0],p[1])).ToArray();
            if(poly.Length<2)continue;
            if(controls!=null && poly.Length==controls.Length && !poly.Where((p,i)=>(p-controls[i]).Length>1e-6).Any())continue;
            found.Add(poly);
        }
        return found;
    }
    void LoadSample(){
        loading=true;var d=samples[sample.SelectedIndex].design;
        mode.SelectedIndex=Math.Max(0,Math.Min(2,d.route_mode));
        double[] n={d.dh,d.i_total,d.c,d.d,d.r,-d.driving_y,d.driving_x,d.sensor_x,d.sensor_y,Math.Atan2(d.vc_y,d.vc_x)*180/Math.PI,d.bezier_index,d.segments_num,d.f,d.driven_x,d.driven_y,d.study_rate,d.gradient_force};
        double[] scoreWeights=d.weights??new[]{d.index1,d.index2,d.index3,d.index4,d.index5,d.index6,d.index7,d.index8,d.index9,d.index10,d.index11,d.index12};
        if(scoreWeights.Length!=12)scoreWeights=Enumerable.Repeat(1.0,12).ToArray();
        for(int i=0;i<12;i++)weights[i].Value=(decimal)Math.Max(0,Math.Min(100,scoreWeights[i]));
        mechanism.SelectedIndex=Math.Max(0,Math.Min(4,d.car_type-1)); iterations.Value=Math.Max(1,Math.Min(3000,d.train_times));
        for(int i=0;i<n.Length;i++)numbers[i].Text=n[i].ToString("R",inv);
        numbers[17].Text=d.map_x.ToString("R",inv);
        numbers[18].Text=d.map_y.ToString("R",inv);
        numbers[19].Text=d.body_length.ToString("R",inv);
        numbers[20].Text=d.body_width.ToString("R",inv);
        numbers[21].Text=d.body_offset_y.ToString("R",inv);
        dataset.SelectedIndex=d.export_type==0 && d.file_format=="CSV"?0:(d.export_type>=1 && d.export_type<=10?d.export_type:10);
        SetFormats(d.file_format);LoadPoints();memory.Gradient=d.optimal_gradient!=null?Vectors(d.optimal_gradient):null;loading=false;Compute();
    }
    static double Number(string s){
        double v=double.Parse(s,NumberStyles.Float,inv);
        if(double.IsNaN(v)||double.IsInfinity(v)||Math.Abs(v)>1000000)throw new FormatException("请输入绝对值不超过一百万的有限数。");
        return v;
    }
    void Compute(){
        try{
            vehicle=null;
            double[] n=numbers.Select(b=>Number(b.Text)).ToArray();
            vehicle=new Vehicle{wheel=n[0],ratio=n[1],arm=n[2],baseDiameter=n[3],pin=n[4],axle=n[5],driveX=n[6],sensorX=n[7],sensorY=n[8],heading=n[9]*Math.PI/180,linkage=mechanism.SelectedIndex,thickness=n[12],drivenX=n[13],drivenY=n[14]};
            double mapX=n[17],mapY=n[18],bodyL=n[19],bodyW=n[20],bodyOffY=n[21];
            if(mapX<=0 || mapY<=0 || bodyL<=0 || bodyW<=0)throw new ArgumentException("地图长度/宽度、车体最大长度/宽度须为正数。");
            plots[0].MapX=mapX;plots[0].MapY=mapY;plots[0].BodyLength=bodyL;plots[0].BodyWidth=bodyW;plots[0].BodyOffsetY=bodyOffY;
            CommitTable();
            // A changed checkpoint list invalidates the old front-control curve.
            // In blended-Bezier mode repair deterministically, without comparing
            // finished candidates: a healthy current polygon (start <=35 deg,
            // max <=25 deg) is bent locally after fixing a start hook; an already
            // pathological polygon is initialized from the first same-route
            // embedded polygon and bent locally. The steer ceiling lives inside
            // Improve/Optimize, so no trial can introduce a sharp corner.
            // Explicit regeneration (按必过点创建 / regenerate_controls) still
            // starts from Seed.
            int degree=0,subdivisions=0;bool valid=false;
            try{degree=(int)Number(numbers[10].Text);subdivisions=(int)Number(numbers[11].Text);valid=degree>=1&&degree<=40&&subdivisions>=2&&subdivisions<=64;}catch(FormatException){}
            double guardSteer=0;bool startBad=false;
            if(mode.SelectedIndex==0 && controls!=null && controls.Length>=2 && valid){
                try{
                    var guardRows=Solver.Run(controls,vehicle,false,degree,subdivisions);
                    guardSteer=Designer.StartSteerDeg(guardRows);
                    startBad=guardSteer>Designer.StartSteerLimit;
                }catch(ArgumentException){startBad=true;}
            }
            var inputControls=controls;
            string adjustNote=null;
            if(mode.SelectedIndex!=1 && (seedNeeded || startBad)){
                int requested=Math.Max(marks.Length,(int)countBox.Value);
                if(mode.SelectedIndex==0 && !seedFromScratch && valid){
                    try{
                        controls=Designer.RepairDirect(controls,vehicle,marks,degree,subdivisions,RescuePolygons(),out adjustNote);
                    }catch(ArgumentException ex){
                        // Do not overwrite the working polygon with an unverified fallback.
                        adjustNote="自动修正未完成："+ex.Message+"；";
                    }
                }else{
                    controls=Designer.Seed(marks,vehicle,requested);
                    if(mode.SelectedIndex==0 && valid){
                        try{controls=Designer.Improve(controls,vehicle,marks,degree,subdivisions,200,()=>false,(i,e)=>{});}catch(ArgumentException){}
                    }
                    adjustNote="已按必过点重建控制点；";
                }
                countBox.Value=Math.Max(2,Math.Min(500,controls.Length));
                memory.Gradient=null;
                seedNeeded=false;seedFromScratch=false;
            }else if(mode.SelectedIndex==0 && valid && !training){
                // A saved design already stuck above the steer ceiling is
                // re-initialized from the same-route sample polygon (direct rule,
                // no comparison of finished candidates).
                double st,mx,gate;
                if(Designer.Evaluate(controls,vehicle,marks,degree,subdivisions,out st,out mx,out gate)<double.MaxValue && mx>Designer.RepairSteerLimit){
                    try{
                        controls=Designer.RepairDirect(controls,vehicle,marks,degree,subdivisions,RescuePolygons(),out adjustNote);
                        countBox.Value=Math.Max(2,Math.Min(500,controls.Length));
                        memory.Gradient=null;
                    }catch(ArgumentException ex){adjustNote="自动修正未完成："+ex.Message+"；";}
                }
            }
            if(showingControls && !ReferenceEquals(controls,inputControls))RefreshTable();
            var pts=mode.SelectedIndex==1?marks:controls;
            if(mode.SelectedIndex==0 && (n[10]<1 || n[10]>40 || n[11]<2 || n[11]>64 || n[10]!=Math.Truncate(n[10]) || n[11]!=Math.Truncate(n[11])))
                throw new ArgumentException("贝塞尔阶数须为 1–40 的整数，每段采样数须为 2–64 的整数。");
            result=Solver.Run(pts,vehicle,mode.SelectedIndex==1,mode.SelectedIndex==0?(int)n[10]:0,(int)n[11]);
            if(mode.SelectedIndex==1)marks=pts;else controls=pts;
            profile=null;profileError=null;replay=null;plots[0].Replay=null;
            try{profile=Solver.CamProfile(result,vehicle);}catch(ArgumentException ex){profileError=ex.Message;}
            radiusView.Enabled=profile!=null;if(profile==null)radiusView.Checked=false;
            plots[2].WorkingRows=result.Count;
            foreach(var p in plots){p.Rows=p.Kind==2 && profile!=null?profile:result;p.Marks=mode.SelectedIndex==1?pts:marks;p.Invalidate();}
            pressurePlot.WorkingRows=result.Count;
            pressurePlot.Rows=profile;
            pressurePlot.Invalidate();
            var last=result.Last();
            double maxSteer=result.Max(r=>Math.Abs(r.Steer))*180/Math.PI;
            string steerNote=maxSteer>22?string.Format("    最大前轮转角 {0:F2}°（超过 22° 默认限制）",maxSteer):string.Format("    最大前轮转角 {0:F2}°",maxSteer);
            int outside=0;double outsideMax=0;
            foreach(var r in result){
                Vec f=r.Front-r.Rear;double fl=f.Length;if(fl<1e-9)continue;f=f*(1/fl);
                Vec c=r.Sensor+f*bodyOffY;
                double ex=bodyL/2*Math.Abs(f.X)+bodyW/2*Math.Abs(f.Y);
                double ey=bodyL/2*Math.Abs(f.Y)+bodyW/2*Math.Abs(f.X);
                double ox=Math.Max(0,Math.Max(ex-c.X,c.X-(mapX-ex)));
                double oy=Math.Max(0,Math.Max(ey-c.Y,c.Y-(mapY-ey)));
                if(ox>1e-6||oy>1e-6){outside++;outsideMax=Math.Max(outsideMax,Math.Max(ox,oy));}
            }
            int gateIndex;
            double worstGate=Designer.WorstOrderedGate(result,marks,out gateIndex);
            string gateNote=string.Format("最差有序打卡：第 {0} 点，偏差 {1:F2} mm",gateIndex+1,worstGate);
            string boundary=outside==0?"未越界":string.Format("【越界】{0} 个姿态，最大 {1:F1} mm",outside,outsideMax);
            string boundaryLine=string.Format("边界：地图 {0:F0}×{1:F0} mm；车体 {2:F0}×{3:F0} mm，中心相对传感器 Y {4:F1} mm；{5}",mapX,mapY,bodyL,bodyW,bodyOffY,boundary);
            status.Text=(adjustNote??"")+string.Format("采样 {0} 点    前轮路程 {1:F2} mm    主动轮路程 {2:F2} mm    凸轮扫角 {3:F2}°{4}\n{5}\n{6}",result.Count,last.FrontS,last.DriveS,last.Phase*180/Math.PI,steerNote,profileError??"凸轮已补齐至 360°，可分别导出理论和实际轮廓。",boundaryLine+"\n"+gateNote);
            if(profile!=null){
                var measurement=Quality.Evaluate(controls,marks,result,profile);
                for(int i=0;i<12;i++)metrics[i].Text=measurement[i].ToString("G6",inv);
            }else foreach(var label in metrics)label.Text="—";
            ArrangePlots();cursor.Value=0;ShowFrame();save.Enabled=true;
        }catch(Exception ex){Dirty();status.Text="计算未完成 · "+ex.Message;}
    }
    public static void Export(string path,List<Row> rows){
        using(var w=new StreamWriter(path,false,new UTF8Encoding(true))){
            w.WriteLine("front_s_mm,drive_s_mm,front_x_mm,front_y_mm,sensor_x_mm,sensor_y_mm,steer_deg,cam_phase_deg,lift_mm,pitch_x_mm,pitch_y_mm,cam_x_mm,cam_y_mm");
            foreach(var r in rows)w.WriteLine(string.Join(",",new[]{r.FrontS,r.DriveS,r.Front.X,r.Front.Y,r.Sensor.X,r.Sensor.Y,r.Steer*180/Math.PI,r.Phase*180/Math.PI,r.Lift,r.Pitch.X,r.Pitch.Y,r.Cam.X,r.Cam.Y}.Select(x=>x.ToString("G17",inv))));
        }
    }
    void ReplayCurrent(){
        try{
            if(profile==null)throw new ArgumentException(profileError??"请先计算单圈凸轮。");
            replay=Simulation.Replay(result,profile,vehicle);plots[0].Replay=replay;plots[0].Invalidate();
            status.Text=string.Format("绿色虚线为理论凸轮回算的传感器轨迹，最大偏差 {0:F3} mm",replay.Select((q,i)=>(q-result[i].Sensor).Length).Max());
        }catch(Exception ex){MessageBox.Show(ex.Message);}
    }
    void CreateControls(){
        try{
            CommitTable();var target=marks;
            // Vehicle inputs are parsed even if the proposed route is initially infeasible.
            Compute();if(vehicle==null)throw new ArgumentException("请先检查小车参数。");
            var seed=Designer.Seed(target,vehicle,Math.Max(target.Length,(int)countBox.Value));
            loading=true;memory.Gradient=null;mode.SelectedIndex=0;controls=seed;marks=target;seedNeeded=false;seedFromScratch=false;countBox.Value=seed.Length;RefreshTable();loading=false;Compute();
        }catch(Exception ex){loading=false;MessageBox.Show(ex.Message);}
    }
    static double[][] Pairs(Vec[] pts){return pts.Select(p=>new[]{p.X,p.Y}).ToArray();}
    void Train(){
        if(training){stop=true;return;}
        try{CommitTable();}catch(Exception ex){MessageBox.Show(ex.Message);return;}
        if(countBox.Value!=controls.Length){CreateControls();if(seedNeeded||result==null)return;}
        if(mode.SelectedIndex!=0){loading=true;mode.SelectedIndex=0;loading=false;}
        Compute();if(result==null)return;
        var locked=new Control[]{parameterTabs,save,train.Parent.Controls.Cast<Control>().First(c=>c.Text=="计算"),dataset,cursor};
        try{
            foreach(var c in locked)c.Enabled=false;
            foreach(var w in weights)w.Enabled=false;animate.Enabled=false;iterations.Enabled=false;playback.Stop();
            training=true;stop=false;train.Text="停止";
            Vec[] best;int degree=(int)Number(numbers[10].Text),sub=(int)Number(numbers[11].Text);
            if(objective.SelectedIndex==1){
                var w=weights.Select(q=>(double)q.Value).ToArray();
                memory.Rate=Number(numbers[15].Text);memory.Force=Number(numbers[16].Text);
                if(memory.Rate<0||memory.Rate>1||memory.Force<=0)throw new ArgumentException("综合优化学习率须在 0–1 之间，扰动幅度须为正。");
                if(w.All(q=>q==0))throw new ArgumentException("请至少设置一个正权重。");
                best=Quality.Optimize(controls,marks,vehicle,degree,sub,(int)iterations.Value,w,()=>stop,
                    (i,cost)=>{status.Text=string.Format("迭代 {0}    综合目标 {1:F4}",i,cost);Application.DoEvents();},memory);
            }else best=Designer.Improve(controls,vehicle,marks,degree,sub,(int)iterations.Value,()=>stop,
                (i,err)=>{status.Text=string.Format("迭代 {0}    按顺序打卡的均方根偏移 {1:F3} mm",i,err);Application.DoEvents();});
            string summary=status.Text;loading=true;if(objective.SelectedIndex==0)memory.Gradient=null;controls=best;RefreshTable();loading=false;Compute();if(result!=null)status.Text=summary+"    已应用\n"+status.Text;
        }catch(Exception ex){MessageBox.Show(ex.Message);}
        finally{training=false;foreach(var w in weights)w.Enabled=true;foreach(var c in locked)c.Enabled=true;train.Text="AI 设计";animate.Enabled=true;iterations.Enabled=true;}
    }
    void OpenProject(){
        using(var dlg=new OpenFileDialog{Filter="设计文件|*.mat;*.json"}){
            if(dlg.ShowDialog()!=DialogResult.OK)return;
            try{
                Design d=Path.GetExtension(dlg.FileName).ToLowerInvariant()==".mat"?Files.ReadMat(dlg.FileName):
                    new JavaScriptSerializer().Deserialize<Design>(File.ReadAllText(dlg.FileName));
                Files.Validate(d);
                samples.Add(new Sample{file=Path.GetFileName(dlg.FileName),design=d});
                sample.Items.Add(Path.GetFileNameWithoutExtension(dlg.FileName));sample.SelectedIndex=samples.Count-1;
            }catch(Exception ex){MessageBox.Show(ex.Message);}
        }
    }
    static Design ReadMemory(){
        try{
            if(!File.Exists(memoryFile))return null;
            var d=new JavaScriptSerializer().Deserialize<Design>(File.ReadAllText(memoryFile));
            Files.Validate(d);return d;
        }catch(Exception){return null;}
    }
    Design Snapshot(){
        if(vehicle==null||controls==null||marks==null)return null;
        var src=samples[sample.SelectedIndex].design;
        var d=new Design{file_format=format.Text,export_type=dataset.SelectedIndex,version=src.version??"3.1.2",
            xmin=src.xmin,xmax=src.xmax,ymin=src.ymin,ymax=src.ymax,line_num=src.line_num,smooth_rate=src.smooth_rate,disturb_gap=src.disturb_gap,disturb_index=src.disturb_index,study_rate=Number(numbers[15].Text),gradient_force=Number(numbers[16].Text),optimal_gradient=memory.Gradient==null?null:Pairs(memory.Gradient),dh=vehicle.wheel,i_total=vehicle.ratio,d=vehicle.baseDiameter,c=vehicle.arm,r=vehicle.pin,
            driving_x=vehicle.driveX,driving_y=-vehicle.axle,sensor_x=vehicle.sensorX,sensor_y=vehicle.sensorY,driven_x=vehicle.drivenX,driven_y=vehicle.drivenY,
            vc_x=Math.Cos(vehicle.heading),vc_y=Math.Sin(vehicle.heading),f=vehicle.thickness,car_type=vehicle.linkage+1,
            segments_num=(int)Number(numbers[11].Text),bezier_index=(int)Number(numbers[10].Text),train_times=(int)iterations.Value,
            pathway_points=Pairs(marks),control_points=Pairs(controls),route_mode=mode.SelectedIndex,
            regenerate_controls=seedNeeded,requested_controls=(int)countBox.Value,weights=weights.Select(w=>(double)w.Value).ToArray(),
            map_x=Number(numbers[17].Text),map_y=Number(numbers[18].Text),body_length=Number(numbers[19].Text),body_width=Number(numbers[20].Text),body_offset_y=Number(numbers[21].Text)};
        for(int i=0;i<12;i++)typeof(Design).GetField("index"+(i+1)).SetValue(d,d.weights[i]);
        return d;
    }
    void SaveMemory(){
        if(training)return;
        try{
            var d=Snapshot();if(d==null)return;
            Directory.CreateDirectory(Path.GetDirectoryName(memoryFile));
            File.WriteAllText(memoryFile,new JavaScriptSerializer().Serialize(d),Encoding.UTF8);
        }catch(Exception){}
    }
    void SaveProject(){
        Compute();if(result==null)return;
        var d=Snapshot();if(d==null)return;
        using(var dlg=new SaveFileDialog{Filter="设计 MAT|*.mat|设计 JSON|*.json",FileName=sample.Text+"-设计",AddExtension=true}){
            if(dlg.ShowDialog()!=DialogResult.OK)return;
            try{if(Path.GetExtension(dlg.FileName).Equals(".mat",StringComparison.OrdinalIgnoreCase))MatProject.Write(dlg.FileName,d);
                else File.WriteAllText(dlg.FileName,new JavaScriptSerializer().Serialize(d),Encoding.UTF8);}catch(Exception ex){MessageBox.Show(ex.Message);}
        }
    }
    Vec[] DataPoints(int kind){
        switch(kind){
            case 1:return marks;
            case 2:return controls;
            case 3:return result.Select(q=>q.Front).ToArray();
            case 4:return result.Select(q=>q.Rear).ToArray();
            case 5:return result.Select(q=>q.Drive).ToArray();
            case 6:return result.Select(q=>q.Driven).ToArray();
            case 7:return result.Select(q=>q.Sensor).ToArray();
            case 8:return result.Select(q=>new Vec(q.FrontS,q.Steer*180/Math.PI)).ToArray();
            case 9:case 10:if(profile==null)throw new ArgumentException(profileError);return profile.Select(q=>kind==9?q.Pitch:q.Cam).ToArray();
            default:throw new ArgumentException("请选择数据类型。");
        }
    }
    void SetFormats(string preferred){
        format.Items.Clear();
        foreach(var name in CamExport.Names){
            if(dataset.SelectedIndex==0 && name!="CSV")continue;
            if(dataset.SelectedIndex!=10 && name=="STEP")continue;
            format.Items.Add(name);
        }
        format.SelectedIndex=Math.Max(0,format.Items.IndexOf(preferred??"scr_spline"));
    }
    void Save(){
        int kind=dataset.SelectedIndex,fmt=Array.IndexOf(CamExport.Names,format.Text);
        string ext=CamExport.Extensions[fmt];
        using(var dialog=new SaveFileDialog{Filter=format.Text+"|*"+ext,DefaultExt=ext.Substring(1),
                FileName=sample.Text+"-"+dataset.Text.Split('（')[0],AddExtension=true}){
            if(dialog.ShowDialog()!=DialogResult.OK)return;
            try{
                if(kind==0)CamExport.Atomic(dialog.FileName,temp=>Export(temp,result));
                else CamExport.Write(dialog.FileName,fmt,DataPoints(kind),kind>=9,vehicle.thickness);
                status.Text="已导出 "+dialog.FileName+(format.Text=="DXF"?"（按毫米、1:1 导入）":"");
            }catch(Exception ex){MessageBox.Show(ex.Message);}
        }
    }
    [STAThread] public static void Main(string[] args){
        Application.EnableVisualStyles();Application.SetCompatibleTextRenderingDefault(false);
        if(args.Length==2 && args[0]=="--baseline"){
            using(var form=new Studio()){
                if(form.result==null)throw new InvalidOperationException(form.status.Text);
                Export(args[1],form.result);
            }
        }else Application.Run(new Studio());
    }
}
}



