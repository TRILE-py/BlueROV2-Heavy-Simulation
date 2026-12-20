from pathlib import Path
import csv,collections.abc
from PIL import Image
from docx import Document
from docx.shared import Cm,Pt,RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from pptx import Presentation
from pptx.util import Inches,Pt as P
from pptx.dml.color import RGBColor as Color
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_AUTO_SIZE
R=Path('docs/final_results')
def area(i):return next(R.glob(str(i)+'_*'))
def rows(p):
 with p.open() as f:return list(csv.reader(f))
title='Xây dựng môi trường mô phỏng và đánh giá các thuật toán điều khiển robot lặn BlueROV2 Heavy phục vụ khảo sát trụ cầu theo hướng Sim-to-Real'
navy='10354B';teal='007772';amber='F6BA68';light='EEF6F6'
doc=Document();sec=doc.sections[0]
sec.page_width=Cm(21);sec.page_height=Cm(29.7);sec.left_margin=Cm(2.45);sec.right_margin=Cm(2.15);sec.top_margin=Cm(2.3);sec.bottom_margin=Cm(2.2)
doc.core_properties.author='';doc.core_properties.title=title
style=doc.styles['Normal'];style.font.name='Liberation Serif';style.font.size=Pt(13);style.paragraph_format.line_spacing=1.24
def label(text,size=11,color=teal,par=None):
 p=par if par!=None else doc.add_paragraph()
 r=p.add_run(text);r.font.name='Liberation Sans';r.bold=True;r.font.size=Pt(size);r.font.color.rgb=RGBColor.from_string(color)
 return p
label('ĐỒ ÁN 2     /     ĐIỀU KHIỂN VÀ TỰ ĐỘNG HÓA',9,teal,sec.header.paragraphs[0])
footer=sec.footer.paragraphs[0];footer.alignment=2;label('BLUEROV2 HEAVY      /      ',9,navy,footer)
field=OxmlElement('w:fldSimple');field.set(qn('w:instr'),'PAGE');footer._p.append(field)
def picture(path,width=16.2,height=10.3):
 w,h=Image.open(path).size
 doc.add_picture(str(path),width=Cm(min(width,height*w/h)));doc.paragraphs[-1].alignment=1
def page():doc.add_page_break()
label('\n\nBÁO CÁO ĐỒ ÁN 2',15);label(title,23,navy)
picture(area('01')/'system.png')
label('Gazebo Harmonic    /    ROS 2 Humble    /    ArduSub SITL',12)
doc.add_paragraph('Phạm vi kiểm chứng gồm mô phỏng vòng kín và biên dịch chéo. Chưa có dữ liệu vận hành trên ROV thực.')
content=Path('tools/final/chapters.txt').read_text().splitlines()
page();label('TÓM TẮT',17,navy)
doc.add_paragraph('Hệ thống được kiểm tra từ mô hình thủy động lực đến điều khiển khoảng cách. Năm mức áp suất xác nhận độ dốc sau hiệu chỉnh đạt 9810 Pa/m. Trong dòng 0,30 m/s, dịch chuyển ngang RMS trong 8 s giảm từ 1,108 m ở Depth Hold xuống 0,010 m ở Position Hold. Mode 22 hạn chế tiến khi áp sát vách nhưng vẫn vượt ngưỡng tới khoảng 17 cm trong lượt nhanh. Các chỉ tiêu dựa trên từng quỹ đạo thử, chưa đại diện cho phân bố ngoài thực địa.')
label('MỤC LỤC',15);n=3
for i,l in enumerate(content):
 if l.startswith('#'):label(f'{l[1:]}   ·   {n}',12,navy)
 else:n+=1
label(f'Phụ lục số liệu và nguồn   ·   {n}',12,navy)
doc.add_paragraph('Ký hiệu. GT là trạng thái chuẩn từ Gazebo. RMSE là căn trung bình bình phương sai số. DVL đo vận tốc đáy. EKF3 ước lượng trạng thái. PHDS là chế độ giới hạn khoảng cách. SITL chạy firmware trong môi trường mô phỏng.')
ppt=Presentation();ppt.slide_width=Inches(13.333);ppt.slide_height=Inches(7.5);ppt.core_properties.author='';ppt.core_properties.title=title
def new(bg='FFFFFF'):
 global slide
 slide=ppt.slides.add_slide(ppt.slide_layouts[6]);fill=slide.background.fill;fill.solid();fill.fore_color.rgb=Color.from_string(bg)
def box(x,y,w,h,fill):
 b=slide.shapes.add_shape(MSO_SHAPE.RECTANGLE,*map(Inches,(x,y,w,h)));b.fill.solid();b.fill.fore_color.rgb=Color.from_string(fill);b.line.fill.background()
def text(x,y,w,h,v,size,c='FFFFFF',bold=False):
 t=slide.shapes.add_textbox(*map(Inches,(x,y,w,h))).text_frame;t.clear();t.word_wrap=True;t.auto_size=MSO_AUTO_SIZE.NONE
 t.margin_top=t.margin_bottom=t.margin_left=t.margin_right=0
 p=t.paragraphs[0];p.text=v;p.font.name='Liberation Sans';p.font.size=P(size);p.font.bold=bold;p.font.color.rgb=Color.from_string(c)
def image(path,x,y,w,h):
 a,b=Image.open(path).size;s=min(w/a,h/b);slide.shapes.add_picture(str(path),Inches(x+(w-a*s)/2),Inches(y+(h-b*s)/2),width=Inches(a*s))
new(navy);box(.68,.7,.78,.09,amber);text(.68,1.1,11.8,.6,'ĐỒ ÁN 2     /     ĐIỀU KHIỂN VÀ TỰ ĐỘNG HÓA',16,amber,True)
text(.68,2,11.8,3.7,title,36,'FFFFFF',True);text(.68,6.45,12,.5,'GAZEBO HARMONIC      /      ROS 2 HUMBLE      /      ARDUSUB SITL',15,'88DFD3')
slide.notes_slide.notes_text_frame.text='Mở đầu bằng tình huống người lái cần quan sát cọc và giữ khoảng hở trong dòng chảy. Giới hạn bằng chứng ở mô phỏng.'
chapter=num=sub=0;report=['# '+title];refs={r[0]:r for r in rows(area('12')/'index.csv')[1:]}
for line in content:
 if line.startswith('#'):
  chapter+=1;sub=0;name=line[1:];report.append(f'## Chương {chapter}. {name}');continue
 num+=1;sub+=1;heading,path,key,a,b=line.split('|');folder,file=path.split('/');pic=area(folder)/(file+'.png')
 src=str(pic.relative_to(R));ref=refs.get(pic.name)
 caption=f'Hình {num}. {heading} — '+(f'{ref[2]}, dòng {ref[3]}–{ref[4]}, {ref[5]}' if ref else src)
 report.extend([f'### {chapter}.{sub}. {heading}','**'+key+'**',a,f'![{caption}]({src})',b])
 page();label(f'CHƯƠNG {chapter}    /    '+name.upper(),10);doc.add_heading(f'{chapter}.{sub}. {heading}',level=1)
 label(key,14,navy);doc.add_paragraph(a);picture(pic);label(caption,9);doc.add_paragraph(b)
 new();box(0,0,13.333,.1,teal);box(9.33,1.42,3.65,5.37,navy)
 text(.44,.23,12.4,.34,f'{chapter:02}   /   '+name.upper(),12,teal,True)
 text(.44,.59,12.4,.75,heading,29 if len(heading)<49 else 26,navy,True)
 image(pic,.28,1.45,8.86,5.27)
 text(9.58,1.76,3.11,2.4,key,18 if len(key)<86 else 16,amber,True)
 hint=b.split('. ')[0].rstrip('.')+'.'
 if len(hint)>150:hint=a.split('. ')[0].rstrip('.')+'.'
 text(9.58,4.18,3.11,2.46,hint,15 if len(hint)<128 else 13)
 text(.45,7,11.7,.29,(ref[2]+f'  L{ref[3]}–{ref[4]}' if ref else src),10,teal)
 text(12.15,6.98,.85,.3,f'{num:02} / 34',11,navy,True)
 slide.notes_slide.notes_text_frame.text=a+'\n\n'+b+'\n\n'+caption
report.append('## Phụ lục kiểm chứng\n\n[Xem bảng và phương pháp](FINAL_TEST_RESULTS.md) · [Điều khiển](ALGORITHM_ANALYSIS.md) · [Mode 22](CUSTOM_MODE_ANALYSIS.md) · [Chuyển giao](SIM_TO_REAL_DEPLOYMENT.md)')
(R/'FINAL_TECHNICAL_REPORT.md').write_text('\n\n'.join(report)+'\n')
def table(path,indices,headers):
 t=doc.add_table(rows=0,cols=len(headers));t.style='Table Grid'
 for i,row in enumerate([headers]+[[r[j] for j in indices] for r in rows(path)[1:]]):
  for cell,v in zip(t.add_row().cells,row):
   if i:
    try:v=f'{float(v):.4f}'.replace('.',',')
    except ValueError:pass
   p=cell.paragraphs[0];p.paragraph_format.space_after=Pt(3);p.paragraph_format.space_before=Pt(3)
   run=p.add_run(v);run.font.size=Pt(10);run.bold=i==0
   if not i:
    sh=OxmlElement('w:shd');sh.set(qn('w:fill'),light);cell._tc.get_or_add_tcPr().append(sh)
page();doc.add_heading('Phụ lục A. Áp suất và độ sâu',1)
table(area('05')/'pressure.csv',[0,2,3,4,5],['Cấu hình','GT (m)','P (Pa)','Suy ra (m)','EKF (m)'])
label('\nĐÁP ỨNG BẬC');table(area('05')/'steps.csv',[0,2,3,4,5,6],['Đích m','RMSE m','EKF m¹','Bias m','tₛ (s)','Vượt m'])
doc.add_paragraph('¹ RMSE của EKF so với GT. Bias tính trên 3 giây cuối. Dải xác lập ±0,05 m. Mỗi hàng là một pha, kể cả pha khởi tạo 1,5 m.')
page();doc.add_heading('Phụ lục B. Dòng và khoảng cách',1)
table(area('07')/'flows.csv',[0,1,2,3,5],['Pha','RMS xy m','Max xy m','RMS h m','Tổng |f| N'])
label('\nVÁCH THỬ');table(area('08')/'wall.csv',[0,1,2,3,5,7],['Lượt','Đầu m','Min m','Vượt m','Nhả m','vₘₐₓ m/s'])
doc.add_paragraph('Xem định nghĩa lượt ở 14_summary/runs.csv. Contact tắt bảo vệ. Giá trị âm biểu diễn mốc đặt đầu đo đi qua mặt phẳng vách.')
page();doc.add_heading('Phụ lục C. Phân bổ và nguồn',1)
table(area('03')/'B.csv',range(9),['Trục']+['T'+str(i) for i in range(1,9)])
doc.add_paragraph('Ba hàng đầu là hướng lực. Ba hàng cuối có đơn vị mét. Mốc tại gốc base_link, trục FLU. Đầu vào là lực N, đầu ra là N và N·m.')
label('TÀI LIỆU VÀ MÃ NGUỒN')
for item in ['T. I. Fossen, Handbook of Marine Craft Hydrodynamics and Motion Control, Wiley. Khung mô hình sáu bậc tự do.','ArduPilot, ArduSub 4.7.2, fb77356. ArduSub/mode_*.cpp, AP_Motors6DOF, AC_AttitudeControl, AC_PosControl, AP_NavEKF3.','nguyentrongtri-05/bluerov_custommode, b1b9f6a. ArduSub/mode_poshold_dist.cpp và libraries/AP_CustomEKF. Giữ ghi nhận tác giả theo GPLv3.','Workspace rov2_ws, src/rov2_gazebo, tools/final, docs/final_audit. Bảng 12_source_code/index.csv ghi đường dẫn, số dòng và SHA-256.','Kết quả từng lượt ở 14_summary/runs.csv và phases.csv. Xem FINAL_TEST_RESULTS.md cho phép thử lỗi, dữ liệu bổ sung và giới hạn.']:
 doc.add_paragraph(item)
page();doc.add_heading('Phụ lục D. Kiểm tra bổ sung',1)
for line in (R/'OBSERVATIONS.md').read_text().splitlines():
 if line.startswith('### '):label(line[4:],12)
 elif line and not line.startswith('#'):doc.add_paragraph(line)
doc.save(R/'BAO_CAO_DO_AN_2_FINAL.docx');ppt.save(R/'SLIDE_DO_AN_2_FINAL.pptx')
