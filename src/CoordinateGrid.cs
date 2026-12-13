using System;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Windows.Forms;

namespace CamStudio {
public class CoordinateGrid : DataGridView {
    public event Action Edited;
    bool updating;
    public CoordinateGrid(){
        Width=268;Height=265;RowHeadersWidth=46;
        AutoSizeColumnsMode=DataGridViewAutoSizeColumnsMode.Fill;
        AllowUserToResizeRows=false;BackgroundColor=Color.White;
        SelectionMode=DataGridViewSelectionMode.CellSelect;
        Columns.Add("X","X (mm)");Columns.Add("Y","Y (mm)");
        foreach(DataGridViewColumn c in Columns)c.SortMode=DataGridViewColumnSortMode.NotSortable;
        CellValueChanged+=(o,e)=>Changed();
        RowsRemoved+=(o,e)=>Changed();
        RowPostPaint+=(o,e)=>TextRenderer.DrawText(e.Graphics,Rows[e.RowIndex].IsNewRow?"+":(e.RowIndex+1).ToString(),Font,
            new Rectangle(e.RowBounds.Left,e.RowBounds.Top,RowHeadersWidth-4,e.RowBounds.Height),ForeColor,TextFormatFlags.Right|TextFormatFlags.VerticalCenter);
    }
    void Changed(){if(!updating && Edited!=null)Edited();}
    public void Display(Vec[] pts){
        updating=true;
        try{Rows.Clear();foreach(var p in pts)Rows.Add(p.X.ToString("R",CultureInfo.InvariantCulture),p.Y.ToString("R",CultureInfo.InvariantCulture));}
        finally{updating=false;}
    }
    static double Value(string text,int row,string axis){
        double n;
        if(!double.TryParse(text,NumberStyles.Float,CultureInfo.InvariantCulture,out n)||double.IsNaN(n)||double.IsInfinity(n)||Math.Abs(n)>1000000)
            throw new FormatException(string.Format("第 {0} 行的 {1} 需要填写有效毫米数。",row+1,axis));
        return n;
    }
    public Vec[] Read(){
        EndEdit();
        var rows=Rows.Cast<DataGridViewRow>().Where(r=>!r.IsNewRow).ToArray();
        if(rows.Length<2||rows.Length>500)throw new FormatException("请填写 2–500 行坐标。");
        return rows.Select((r,i)=>new Vec(Value(Convert.ToString(r.Cells[0].Value),i,"X"),Value(Convert.ToString(r.Cells[1].Value),i,"Y"))).ToArray();
    }
    public void PastePairs(string text,int start){
        var lines=text.TrimEnd('\r','\n').Replace("\r","").Split('\n');
        if(start<0||start+lines.Length>500)throw new FormatException("坐标最多 500 行。");
        var pairs=lines.Select((line,i)=>{
            var cells=line.Contains("\t")?line.Split('\t'):line.Trim().Split(new[]{',','，',' '},StringSplitOptions.RemoveEmptyEntries);
            if(cells.Length!=2)throw new FormatException("请复制两列 X、Y 数值。");
            return new Vec(Value(cells[0],start+i,"X"),Value(cells[1],start+i,"Y"));
        }).ToArray();
        updating=true;
        try{
            for(int i=0;i<pairs.Length;i++){
                int row=start+i;
                if(row==Rows.Count-1)Rows.Add();
                Rows[row].Cells[0].Value=pairs[i].X.ToString("R",CultureInfo.InvariantCulture);
                Rows[row].Cells[1].Value=pairs[i].Y.ToString("R",CultureInfo.InvariantCulture);
            }
        }finally{updating=false;}
        Changed();
    }
    protected override bool ProcessCmdKey(ref Message msg, Keys keys){
        if(keys==(Keys.Control|Keys.V)){
            var clip=Clipboard.GetText();
            if(clip.IndexOfAny(new[]{'\t','\n',',','，'})>=0){
                try{EndEdit();PastePairs(clip,CurrentCell==null?0:CurrentCell.RowIndex);}
                catch(Exception ex){MessageBox.Show(ex.Message);}
                return true;
            }
        }
        return base.ProcessCmdKey(ref msg,keys);
    }
}
}
