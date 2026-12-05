from pathlib import Path
import json, math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
from reportlab.graphics.shapes import Drawing, Rect, String, Line, Polygon
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Table, TableStyle, Image, PageBreak, Preformatted
from reportlab.lib import colors
from reportlab.lib.styles import getSampleStyleSheet, ParagraphStyle
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.enums import TA_LEFT
from matplotlib import font_manager

ROOT=Path(__file__).resolve().parents[2]
TMP=ROOT/'report/source/.build'; OUT=ROOT/'report'; TMP.mkdir(parents=True,exist_ok=True); OUT.mkdir(parents=True,exist_ok=True)
L1,L2=.18,.15
m1,m2,mp=.12,.10,.05
r1,r2=L1/2,L2/2
I1,I2=m1*L1**2/12,m2*L2**2/12
g=9.81
a=I1+I2+m1*r1**2+m2*(L1**2+r2**2)+mp*(L1**2+L2**2)
b=m2*L1*r2+mp*L1*L2
d=I2+m2*r2**2+mp*L2**2
def ik(x,y):
    q2=np.arccos((x*x+y*y-L1*L1-L2*L2)/(2*L1*L2))
    return np.array([np.arctan2(y,x)-np.arctan2(L2*np.sin(q2),L1+L2*np.cos(q2)),q2])
cal=json.loads((ROOT/'coding/gui/calibration.json').read_text())
blocks=cal['pick_place']['blocks']
def mapped(pose):
    # Illustrative mounting convention, not a calibrated linkage transform.
    return np.deg2rad([90-pose['link1'],180-pose['link2']])
q0=mapped(blocks['1']['pick']['down']); qf=mapped(blocks['1']['place']['down']); delta=qf-q0
def fk(q):
    return np.array([L1*np.cos(q[0])+L2*np.cos(q[0]+q[1]),L1*np.sin(q[0])+L2*np.sin(q[0]+q[1])])
def jac(q):
    return np.array([[-L1*np.sin(q[0])-L2*np.sin(q.sum()),-L2*np.sin(q.sum())],[L1*np.cos(q[0])+L2*np.cos(q.sum()),L2*np.cos(q.sum())]])
def dynamics(q,v):
    c,s=np.cos(q[1]),np.sin(q[1])
    M=np.array([[a+2*b*c,d+b*c],[d+b*c,d]])
    h=np.array([-b*s*(2*v[0]*v[1]+v[1]**2),b*s*v[0]**2])
    G=g*np.array([(m1*r1+(m2+mp)*L1)*np.cos(q[0])+(m2*r2+mp*L2)*np.cos(q.sum()),(m2*r2+mp*L2)*np.cos(q.sum())])
    return M,h,G
def ref(t):
    if t>2: return qf,np.zeros(2),np.zeros(2)
    return q0+delta*(3*t*t/4-2*t**3/8),delta*(1.5*t-.75*t*t),delta*(1.5-1.5*t)
def rhs(t,z):
    q,v=z[:2],z[2:]; qr,vr,ar=ref(t)
    M,h,G=dynamics(q,v)
    tau=M@(ar+20*(vr-v)+100*(qr-q))+h+G
    return np.r_[v,np.linalg.solve(M,tau-h-G)]
times=np.linspace(0,3,1501)
sol=solve_ivp(rhs,[0,3],np.r_[q0+np.deg2rad([5,-5]),[0,0]],rtol=1e-10,atol=1e-12,dense_output=True,max_step=.005)
z=sol.sol(times); refs=np.array([ref(t)[0] for t in times]).T
err=refs-z[:2]
tt=np.linspace(0,2,1001)
qr=np.array([ref(t)[0] for t in tt]); vr=np.array([ref(t)[1] for t in tt]); ar=np.array([ref(t)[2] for t in tt])
path=np.array([fk(q) for q in qr])
tau_nom=[]
for q,v,acc in zip(qr,vr,ar):
    M,h,G=dynamics(q,v); tau_nom.append(M@acc+h+G)
tau_nom=np.array(tau_nom)
tau_cl=[]
for t,zz in zip(times,z.T):
    q,v=zz[:2],zz[2:]; qt,vt,at=ref(t); M,h,G=dynamics(q,v)
    tau_cl.append(M@(at+20*(vt-v)+100*(qt-q))+h+G)
tau_cl=np.array(tau_cl)
threshold=np.deg2rad(.1)
bad=np.where(np.max(np.abs(err),axis=0)>threshold)[0]
settle=times[bad[-1]+1]
Mnum,hnum,Gnum=dynamics(q0,np.array([.5,.5])); taunum=Mnum@np.ones(2)+hnum+Gnum
stats={'q_pick_rad':q0.tolist(),'q_place_rad':qf.tolist(),'I_kg_m2':[I1,I2],'a_b_d':[a,b,d],
       'M_pick':Mnum.tolist(),'h_pick':hnum.tolist(),'G_pick':Gnum.tolist(),'tau_sample':taunum.tolist(),
       'nominal_peak_abs_torque_Nm':np.max(np.abs(tau_nom),axis=0).tolist(),
       'ideal_feedback_peak_abs_torque_Nm':np.max(np.abs(tau_cl),axis=0).tolist(),
       'settling_to_0p1_deg_s':float(settle),'error_at_2_s_deg':np.rad2deg(err[:,1000]).tolist(),
       'max_joint_speed_rad_s':np.max(np.abs(vr),axis=0).tolist()}
(TMP/'calculation_results.json').write_text(json.dumps(stats,indent=2))

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.spines.top':False,'axes.spines.right':False,'axes.labelcolor':'#263442','text.color':'#263442','axes.titleweight':'bold','axes.grid':True,'grid.alpha':.2,'savefig.facecolor':'white'})
navy='#203C50'; teal='#187F83'; orange='#B66B36'
def save(fig,name):
    fig.savefig(TMP/name,dpi=190,bbox_inches='tight'); plt.close(fig)
for name,file in [('Body','DejaVuSerif.ttf'),('BodyBold','DejaVuSerif-Bold.ttf'),('Sans','DejaVuSans.ttf'),('SansBold','DejaVuSans-Bold.ttf'),('Mono','DejaVuSansMono.ttf')]:
    family='DejaVu Serif' if name.startswith('Body') else ('DejaVu Sans Mono' if name=='Mono' else 'DejaVu Sans')
    font_path=font_manager.findfont(font_manager.FontProperties(family=family,weight='bold' if 'Bold' in name else 'normal'))
    pdfmetrics.registerFont(TTFont(name,font_path))
pdfmetrics.registerFontFamily('Body',normal='Body',bold='BodyBold',italic='Body',boldItalic='BodyBold')
pdfmetrics.registerFontFamily('Sans',normal='Sans',bold='SansBold',italic='Sans',boldItalic='SansBold')
styles=getSampleStyleSheet()
styles.add(ParagraphStyle(name='Text',fontName='Body',fontSize=9.6,leading=14.4,spaceAfter=8,textColor=colors.HexColor('#24323D')))
styles.add(ParagraphStyle(name='Heading',fontName='SansBold',fontSize=17,leading=22,spaceAfter=13,textColor=colors.HexColor(navy)))
styles.add(ParagraphStyle(name='Sub',fontName='SansBold',fontSize=11,leading=15,spaceBefore=8,spaceAfter=6,textColor=colors.HexColor(navy)))
styles.add(ParagraphStyle(name='SmallText',fontName='Sans',fontSize=8,leading=11,spaceAfter=5,textColor=colors.HexColor('#51616D')))
styles.add(ParagraphStyle(name='Cell',fontName='Sans',fontSize=8.3,leading=11))
styles.add(ParagraphStyle(name='CellHead',fontName='SansBold',fontSize=8.1,leading=11,textColor=colors.white))
styles.add(ParagraphStyle(name='EquationText',fontName='Mono',fontSize=8.7,leading=13,spaceAfter=7))
story=[]; eqnum=0
def p(s): story.append(Paragraph(s,styles['Text']))
def small(s): story.append(Paragraph(s,styles['SmallText']))
def h(s): story.append(Paragraph(s,styles['Heading']))
def sub(s): story.append(Paragraph(s,styles['Sub']))
def eq(s):
    global eqnum
    s=s.replace(r'\frac12',r'\frac{1}{2}').replace(r'\boldsymbol',r'\mathbf')
    eqnum+=1
    fig=plt.figure(figsize=(7,.5)); txt=fig.text(.01,.5,'$'+s+'$',fontsize=12,va='center',color=navy)
    fig.canvas.draw(); bbox=txt.get_window_extent().transformed(fig.dpi_scale_trans.inverted()).expanded(1.03,1.35)
    fn=TMP/f'eq_{eqnum}.png';fig.savefig(fn,dpi=220,bbox_inches=bbox);plt.close(fig)
    im=Image(str(fn)); factor=min(1,470/im.imageWidth*220/72)
    im.drawWidth=im.imageWidth*72/220*factor;im.drawHeight=im.imageHeight*72/220*factor;im.hAlign='LEFT'
    story.append(im);story.append(Spacer(1,5))
def table(headers,rows,widths):
    data=[[Paragraph(str(x),styles['CellHead']) for x in headers]]+[[Paragraph(str(x),styles['Cell']) for x in row] for row in rows]
    t=Table(data,colWidths=widths,hAlign='LEFT',repeatRows=1)
    t.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),colors.HexColor(navy)),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),8),('RIGHTPADDING',(0,0),(-1,-1),8),('TOPPADDING',(0,0),(-1,-1),6),('BOTTOMPADDING',(0,0),(-1,-1),6),('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.HexColor('#F0F4F5'),colors.white]),('GRID',(0,0),(-1,-1),.35,colors.HexColor('#D9D9D9'))]))
    story.append(t);story.append(Spacer(1,9))
def page():story.append(PageBreak())
def fmt(v,n=6):return f'{v:.{n}f}'

small('ROBOT CONTROL  /  ACADEMIC PROJECT REPORT  /  1 DECEMBER 2026')
h('Kinematic and Dynamic Analysis<br/>of a Two-Link Robotic Arm')
p('<b>Scope:</b> forward and inverse kinematics, Jacobian analysis, joint dynamics, trajectory planning and ideal computed-torque control using saved three-block poses, with connection diagrams and PCB design screenshots.')
sub('Abstract')
p('This report develops a two-joint planar model of the project arm using link lengths of 0.18 m and 0.15 m. We use the saved Block 1 pickup and destination commands to define a two-second model transfer under an assumed servo-to-joint mapping. A rigid-link dynamic model is then used to estimate joint torque and demonstrate closed-loop tracking in simulation. The geometry is supplied by the project team; the masses, payload, servo mounting convention and timing are assumptions. All predicted positions, torques and tracking results are theoretical; no physical accuracy measurement is claimed. The report also records all three saved jobs, evaluates angular sensitivity and documents the active control wiring.')
sub('1. Model and input data')
p('The shoulder and elbow are treated as ideal revolute joints operating in a vertical plane. Base rotation, rail translation and gripper actuation are excluded from the planar calculations and documented separately in Sections 9 to 12. The endpoint represents the gripping location at the end of link 2; no additional tool offset is included.')
table(['Parameter','Value','Basis'],[
('Link lengths, L₁ / L₂','0.18 / 0.15 m','Team-supplied; assumed pivot-to-pivot'),
('Link masses, m₁ / m₂','0.12 / 0.10 kg','Assumed uniform links'),
('Endpoint payload, mₚ','0.05 kg','Assumed point mass'),
('Gravity / transfer time','9.81 m/s² / 2.00 s','Standard gravity / assumed duration')],[145,125,200])

page();h('2. Forward and Inverse Kinematics')
sub('2.1 Coordinate and angle definitions')
p('The shoulder is the origin. The x-axis points forward and the y-axis points upward. Angle θ₁ is measured counterclockwise from +x to link 1; θ₂ is the relative angle from link 1 to link 2. Trigonometric calculations use radians unless degrees are explicitly shown.')
eq(r'x=L_1\cos\theta_1+L_2\cos(\theta_1+\theta_2)')
eq(r'y=L_1\sin\theta_1+L_2\sin(\theta_1+\theta_2)')
sub('2.2 Inverse solution')
p('The saved Link 1 and Link 2 values are commanded servo angles, not joint sensor measurements. For this calculation only, assume θ₁ = 90° − s₁ and θ₂ = 180° − s₂. This illustrative convention has not been calibrated for the parallel linkage; physical endpoint coordinates cannot be established from these commands alone.')
p('Squaring and adding the position equations gives x² + y² = L₁² + L₂² + 2L₁L₂ cos θ₂. We choose the positive-θ₂ branch consistently for both task points.')
eq(r'c_2=\frac{x^2+y^2-L_1^2-L_2^2}{2L_1L_2},\qquad \theta_2=\operatorname{atan2}(\sqrt{1-c_2^2},c_2)')
eq(r'\theta_1=\operatorname{atan2}(y,x)-\operatorname{atan2}(L_2\sin\theta_2,L_1+L_2\cos\theta_2)')
table(['Task point','Coordinates (m)','θ₁ (deg)','θ₂ (deg)'],[('Pick, P',f'({fk(q0)[0]:.4f}, {fk(q0)[1]:.4f})',f'{np.rad2deg(q0[0]):.2f}',f'{np.rad2deg(q0[1]):.2f}'),('Place, Q',f'({fk(qf)[0]:.4f}, {fk(qf)[1]:.4f})',f'{np.rad2deg(qf[0]):.2f}',f'{np.rad2deg(qf[1]):.2f}')],[100,150,110,110])
sub('2.3 Worked calculation at the pick point')
eq(r'c_2=\frac{x^2+y^2-0.18^2-0.15^2}{2(0.18)(0.15)}='+f'{np.cos(q0[1]):.6f}')
eq(r'\theta_1='+f'{q0[0]:.6f}'+r'\ \mathrm{rad},\qquad\theta_2='+f'{q0[1]:.6f}'+r'\ \mathrm{rad}')
p(f'Block 1 pickup commands s₁ = 115° and s₂ = 97° give θ₁ = −25° and θ₂ = 83°. Forward substitution gives ({fk(q0)[0]:.6f}, {fk(q0)[1]:.6f}) m. Destination commands 48° and 85° give θ₁ = 42° and θ₂ = 95°, predicting ({fk(qf)[0]:.6f}, {fk(qf)[1]:.6f}) m. Inverse recovery checks algebraic consistency, not physical accuracy.')
sub('2.4 Reachability and interpretation')
eq(r'|L_1-L_2|\leq\sqrt{x^2+y^2}\leq L_1+L_2\quad\Rightarrow\quad0.03\leq r\leq0.33\ \mathrm{m}')
p('The pick and place radii are 0.2480 m and 0.2240 m, respectively. Both satisfy this ideal reach condition. The alternative inverse solution has negative θ₂ and is not used here. A negative shoulder angle means link 1 is below the horizontal; it does not imply a negative servo command. Mechanical limits and the actual servo-to-joint mapping remain to be measured.')

page();h('3. Jacobian and Endpoint Velocity')
p('Differentiating the forward position equations relates joint velocity to endpoint velocity. Let q = [θ₁, θ₂]ᵀ and p = [x, y]ᵀ.')
eq(r'\dot{\mathbf{p}}=J(\mathbf{q})\dot{\mathbf{q}}')
table(['Element','Expression'],[
('J₁₁','−L₁ sin θ₁ − L₂ sin(θ₁ + θ₂)'),('J₁₂','−L₂ sin(θ₁ + θ₂)'),
('J₂₁','L₁ cos θ₁ + L₂ cos(θ₁ + θ₂)'),('J₂₂','L₂ cos(θ₁ + θ₂)')],[85,385])
sub('3.1 Numerical example at the pick pose')
p('The Jacobian at the pick configuration is shown below. Each row maps angular velocity in rad/s to Cartesian velocity in m/s; its entries are commonly expressed in m/rad.')
story.append(Preformatted(f'J(P) = [ {jac(q0)[0,0]: .6f}  {jac(q0)[0,1]: .6f} ]\n       [ {jac(q0)[1,0]: .6f}  {jac(q0)[1,1]: .6f} ]',styles['EquationText']))
p('For an illustrative instantaneous joint velocity q̇ = [0.50, 0.50]ᵀ rad/s:')
velocity=jac(q0)@np.array([.5,.5])
eq(r'\dot{x}='+f'{velocity[0]:.6f}'+r'\ \mathrm{m/s},\qquad\dot{y}='+f'{velocity[1]:.6f}'+r'\ \mathrm{m/s}')
eq(r'\|\dot{\mathbf{p}}\|='+f'{np.linalg.norm(velocity):.6f}'+r'\ \mathrm{m/s}')
small('This velocity example is a separate sample state; the planned transfer starts at rest.')
sub('3.2 Singular configurations')
eq(r'\det J=L_1L_2\sin\theta_2')
p('The ideal arm becomes singular when θ₂ = 0 or ±π: the links are collinear and the endpoint loses one instantaneous direction of motion. At the pick pose, det J = 0.026799 m², so the Jacobian is invertible.')
eq(r'\dot{\mathbf{q}}=J^{-1}(\mathbf{q})\dot{\mathbf{p}}\qquad(\det J\neq0)')
p('Near a singularity, a modest requested endpoint velocity can require large joint velocities. The proposed transfer keeps θ₂ between 83° and 95°, away from these collinear configurations. This does not establish collision clearance for the physical arm.')

page();h('4. Dynamic Model')
sub('4.1 Assumptions and energy formulation')
p('We represent each link as a uniform rigid rod and the payload as a point mass at the endpoint. Joint friction, gearbox inertia, compliance and the additional moving members of the real linkage are omitted. All numerical torque results therefore describe the assumed model, rather than a verified actuator requirement.')
eq(r'r_1=L_1/2=0.090\ \mathrm{m},\qquad r_2=L_2/2=0.075\ \mathrm{m}')
eq(r'I_1=m_1L_1^2/12=0.000324\ \mathrm{kg\,m^2}')
eq(r'I_2=m_2L_2^2/12=0.0001875\ \mathrm{kg\,m^2}')
p('The link centres of mass are p₁ = [r₁ cos θ₁, r₁ sin θ₁]ᵀ and p₂ = [L₁ cos θ₁ + r₂ cos(θ₁ + θ₂), L₁ sin θ₁ + r₂ sin(θ₁ + θ₂)]ᵀ. The payload position is the endpoint p.')
eq(r'T=\frac12m_1\|\dot{\mathbf{p}}_1\|^2+\frac12I_1\dot\theta_1^2+\frac12m_2\|\dot{\mathbf{p}}_2\|^2+\frac12I_2(\dot\theta_1+\dot\theta_2)^2+\frac12m_p\|\dot{\mathbf{p}}\|^2')
eq(r'V=g[m_1r_1\sin\theta_1+m_2(L_1\sin\theta_1+r_2\sin(\theta_1+\theta_2))+m_py]')
eq(r'\tau_i=\frac{d}{dt}\left(\frac{\partial T}{\partial\dot\theta_i}\right)-\frac{\partial T}{\partial\theta_i}+\frac{\partial V}{\partial\theta_i}')
sub('4.2 Equations of motion')
eq(r'\boldsymbol{\tau}=M(\mathbf{q})\ddot{\mathbf{q}}+\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})+\mathbf{G}(\mathbf{q})')
p('Here h is the complete Coriolis and centrifugal vector, equivalent to C(q, q̇)q̇. Define the following constant coefficients, in kg m²:')
eq(r'a=I_1+I_2+m_1r_1^2+m_2(L_1^2+r_2^2)+m_p(L_1^2+L_2^2)=0.008031')
eq(r'b=m_2L_1r_2+m_pL_1L_2=0.002700,\qquad d=I_2+m_2r_2^2+m_pL_2^2=0.001875')
eq(r'M_{11}=a+2b\cos\theta_2,\quad M_{12}=M_{21}=d+b\cos\theta_2,\quad M_{22}=d')
eq(r'h_1=-b\sin\theta_2(2\dot\theta_1\dot\theta_2+\dot\theta_2^2),\qquad h_2=b\sin\theta_2\dot\theta_1^2')
eq(r'G_1=g[(m_1r_1+(m_2+m_p)L_1)\cos\theta_1+(m_2r_2+m_pL_2)\cos(\theta_1+\theta_2)]')
eq(r'G_2=g(m_2r_2+m_pL_2)\cos(\theta_1+\theta_2)')

page();h('5. Numerical Dynamics and Joint Torque')
p('To demonstrate the complete dynamic calculation, we evaluate the pick configuration with the same illustrative velocity used in Section 3 and an assumed acceleration of 1 rad/s² at each joint. This sample is independent of the rest-to-rest trajectory.')
eq(r'\mathbf{q}=['+f'{q0[0]:.6f},\ {q0[1]:.6f}'+r']^T\ \mathrm{rad}')
eq(r'\dot{\mathbf{q}}=[0.50,\ 0.50]^T\ \mathrm{rad/s},\qquad\ddot{\mathbf{q}}=[1.00,\ 1.00]^T\ \mathrm{rad/s^2}')
sub('5.1 Inertia, velocity and gravity terms')
story.append(Preformatted(f'M = [ {Mnum[0,0]:.6f}  {Mnum[0,1]:.6f} ] kg m²\n    [ {Mnum[1,0]:.6f}  {Mnum[1,1]:.6f} ]',styles['EquationText']))
table(['Contribution','Joint 1 (N m)','Joint 2 (N m)'],[
('Inertia, Mq̈',f'{(Mnum@np.ones(2))[0]:.6f}',f'{(Mnum@np.ones(2))[1]:.6f}'),
('Coriolis / centrifugal, h',f'{hnum[0]:.6f}',f'{hnum[1]:.6f}'),
('Gravity, G',f'{Gnum[0]:.6f}',f'{Gnum[1]:.6f}'),
('Total, τ',f'{taunum[0]:.6f}',f'{taunum[1]:.6f}')],[230,120,120])
eq(r'\tau_1='+f'{(Mnum@np.ones(2))[0]:.6f}{hnum[0]:+.6f}+{Gnum[0]:.6f}={taunum[0]:.6f}'+r'\ \mathrm{N\,m}')
eq(r'\tau_2='+f'{(Mnum@np.ones(2))[1]:.6f}+{hnum[1]:.6f}+{Gnum[1]:.6f}={taunum[1]:.6f}'+r'\ \mathrm{N\,m}')
sub('5.2 Interpretation')
p('Gravity is the dominant contribution in this example. The shoulder supports both links and the payload, while the elbow supports the distal link and payload. At rest, the velocity and acceleration terms vanish, but the holding torque remains equal to G(q).')
p('The results are joint torques. They cannot be compared directly with servo shaft ratings until the linkage transmission and efficiency are known. Actual actuator selection must also allow for the moving brackets, gripper mass, friction and transient loads.')
sub('5.3 What changes after measurement')
p('The two confirmed lengths can remain in the model if they represent the effective joint spacing. Replace the assumed link masses, centres of mass, inertia estimates and payload with measured values. If the physical parallel linkage does not match a serial two-link chain, identify the servo-angle mapping before applying these equations to hardware.')

page();h('6. Joint-Space Trajectory Planning')
p('We plan a rest-to-rest transfer from the pick pose to the place pose over T = 2 s. For each joint, impose q(0) = q₀, q(T) = qf and q̇(0) = q̇(T) = 0. A cubic interpolation satisfies these four boundary conditions.')
eq(r'\mathbf{q}_d(t)=\mathbf{q}_0+\Delta\mathbf{q}\left[3(t/T)^2-2(t/T)^3\right],\quad\Delta\mathbf{q}=\mathbf{q}_f-\mathbf{q}_0')
eq(r'\dot{\mathbf{q}}_d=\Delta\mathbf{q}(6t/T^2-6t^2/T^3),\quad\ddot{\mathbf{q}}_d=\Delta\mathbf{q}(6/T^2-12t/T^3)')
sub('6.1 Numerical trajectories, with angles in radians')
eq(r'\theta_{1d}(t)='+f'{q0[0]:.6f}{.75*delta[0]:+.6f}'+r't^2'+f'{-.25*delta[0]:+.6f}'+r't^3')
eq(r'\theta_{2d}(t)='+f'{q0[1]:.6f}{.75*delta[1]:+.6f}'+r't^2'+f'{-.25*delta[1]:+.6f}'+r't^3,\quad0\leq t\leq2')
table(['Quantity','Joint 1','Joint 2'],[('Total angle change',f'{np.rad2deg(delta[0]):.2f}°',f'{np.rad2deg(delta[1]):.2f}°'),('Peak absolute velocity',f'{np.max(np.abs(vr[:,0])):.4f} rad/s',f'{np.max(np.abs(vr[:,1])):.4f} rad/s'),('Peak absolute acceleration',f'{np.max(np.abs(ar[:,0])):.4f} rad/s²',f'{np.max(np.abs(ar[:,1])):.4f} rad/s²')],[230,120,120])
p('The position and velocity are continuous. Acceleration is nonzero at the transfer boundaries, so joining this segment to a stationary hold creates acceleration steps. A quintic trajectory with zero endpoint acceleration would be a suitable later refinement if smoother torque transitions are required.')

page();h('7. Transfer Path and Closed-Loop Control')
p(f'The joint-space interpolation produces a curved endpoint path. Evaluating the dynamic model along the trajectory gives sampled peak absolute nominal torques of {np.max(np.abs(tau_nom[:,0])):.4f} N m at the shoulder and {np.max(np.abs(tau_nom[:,1])):.4f} N m at the elbow. These values exclude corrective feedback for an initial tracking error.')
sub('7.1 Computed-torque control law')
p('Let e = qd − q and ė = q̇d − q̇. With ideal torque actuation and a matching dynamic model, the commanded torque is:')
eq(r'\boldsymbol{\tau}=M(\mathbf{q})[\ddot{\mathbf{q}}_d+K_v\dot{\mathbf{e}}+K_p\mathbf{e}]+\mathbf{h}(\mathbf{q},\dot{\mathbf{q}})+\mathbf{G}(\mathbf{q})')
eq(r'K_p=\operatorname{diag}(100,100)\ \mathrm{s^{-2}},\qquad K_v=\operatorname{diag}(20,20)\ \mathrm{s^{-1}}')
p('Substitution into the plant equation cancels the matching nonlinear terms and gives the closed-loop error equation:')
eq(r'\ddot{\mathbf{e}}+K_v\dot{\mathbf{e}}+K_p\mathbf{e}=0')
p('Each ideal joint error has characteristic polynomial s² + 20s + 100 = (s + 10)². The response is critically damped, with natural frequency 10 rad/s.')
sub('7.2 Simulation setup')
table(['Setting','Value'],[('Plant / controller','Same rigid-link model; unlimited ideal joint torque'),('Initial angle offset from desired','Joint 1: +5°; joint 2: −5°'),('Initial velocity / duration','Both zero / 3 s, including a 1 s final hold'),('Numerical method','Adaptive RK45; max step 0.005 s; relative tolerance 10⁻¹⁰, absolute tolerance 10⁻¹²')],[175,295])
p('The physical arm uses position-commanded hobby servos without joint feedback to the Arduino or direct torque commands. This is a theoretical demonstration; the separate rail PID is outside this two-joint scope.')

page();h('8. Simulation Results and Discussion')
table(['Result','Calculated value'],[('Time for both errors to remain within ±0.1°',f'{settle:.3f} s (0.002 s output spacing)'),('Absolute tracking error at t = 2 s',f'{abs(np.rad2deg(err[0,1000])):.8f}° per joint'),('Peak absolute feedback-run torque',f'Joint 1: {np.max(np.abs(tau_cl[:,0])):.4f} N m; joint 2: {np.max(np.abs(tau_cl[:,1])):.4f} N m')],[270,200])
p('With zero initial error velocity, the ideal error response is e(t) = e(0)(1 + 10t)exp(−10t). Its decay agrees with the simulated tracking response. The small final error follows from exact model cancellation and unlimited torque; it should not be interpreted as the accuracy achievable by the assembled robot.')
sub('8.1 Main findings and limits')
p('The assumed mapping converts the saved Block 1 commands into model points inside the ideal workspace; inverse recovery reproduces the mapped angles. The transfer avoids collinear singularities. Gravity dominates the sample loading, while the selected gains remove the imposed error in the ideal simulation.')
p('Collision clearance, servo limits and grasp success are not verified. The two-pose simulation excludes approach, lift, clearance, release and retreat; the GUI sequence adds these stages. Actual linkage geometry, mass distribution, friction and servo behaviour may change the results substantially.')
sub('8.2 Measurements needed for the final revision')
p('Measure link and tool masses, centres of mass, payload, effective pivot spacing, joint limits and the servo-to-joint mapping. Measure the actual task coordinates and compare them with the conditional predictions in Section 10.')

page();h('9. Saved Three Block Pose Inventory')
p('The following values are read directly from coding/gui/calibration.json. They are controller command setpoints captured by the GUI, not independent measurements of actual servo shaft angles. X is in GUI encoder ticks, with right-positive convention.')
rows=[]
for number,block in blocks.items():
    for endpoint in ('pick','place'):
        for height in ('up','down'):
            pose=block[endpoint][height]
            rows.append((number,endpoint.title()+' '+('Hover' if height=='up' else 'Down'),pose['x_ticks'],pose['base'],pose['link1'],pose['link2'],pose['gripper']))
table(['Block','Saved pose','X ticks','Base °','Link 1 °','Link 2 °','Grip °'],rows,[45,104,65,62,65,65,64])
sub('9.1 Shared pose and gripper playback')
t=cal['pick_place']['travel']
p(f'Travel clearance stores Base {t["base"]}°, Link 1 {t["link1"]}°, Link 2 {t["link2"]}° and Gripper {t["gripper"]}°. Its stored X value is ignored during playback: travel clearance changes arm posture without moving the belt.')
p(f'The current routine opens the gripper to {cal["servos"]["gripper"]["open"]}° and closes to its configured maximum of {cal["servos"]["gripper"]["max"]}°, holding for one second after closing. Recorded per-pose gripper values above are retained in the file but do not determine the routine opening and closing commands.')
sub('9.2 Storage and rail reference')
p('All block poses remain in the PC calibration file. Arduino EEPROM stores servo limits and Home settings plus motion and homing configuration; it does not contain these three taught jobs. Transfer the calibration file with the Windows GUI. Re-establish the physical rail zero before using saved X values.')
p('The saved rail scale is not validated here. Some saved X positions exceed the recorded calibration span; no physical rail distance or travel-limit compliance is inferred from those counts. The configured arrival tolerance is ±100 ticks, which is a software threshold rather than measured positioning accuracy.')

page();h('10. Conditional Positions and Angular Sensitivity')
p('Apply the explicitly assumed mapping θ₁ = 90° − Link 1 and θ₂ = 180° − Link 2 to each lowered pose. The coordinates below are shoulder-local planar predictions using L₁ = 180 mm and L₂ = 150 mm. They exclude rail translation, base rotation, shoulder height and gripper offset.')
rows=[]
for number,block in blocks.items():
    for endpoint in ('pick','place'):
        q=mapped(block[endpoint]['down']); xy=fk(q)*1000
        rows.append((number,endpoint.title(),f'{np.rad2deg(q[0]):.0f}',f'{np.rad2deg(q[1]):.0f}',f'{xy[0]:.1f}',f'{xy[1]:.1f}'))
table(['Block','Down pose','θ₁ °','θ₂ °','x mm','y mm'],rows,[45,105,65,65,95,95])
sub('10.1 Effect of an assumed angular deviation')
p('For a sensitivity scenario only, allow each model joint to differ by up to ±2°. This is an assumed deviation, not a measured servo error or a statistical confidence interval. A first-order estimate follows δp ≈ J(q)δq.')
eq(r'\|\delta\mathbf{p}\|\leq(\|J_{:,1}\|+\|J_{:,2}\|)\varepsilon,\qquad\varepsilon=2\pi/180')
rows=[]
for number,block in blocks.items():
    q=mapped(block['place']['down']); bound=np.linalg.norm(jac(q),axis=0).sum()*np.deg2rad(2)*1000
    sampled=max(np.linalg.norm(fk(q+np.deg2rad([e1,e2]))-fk(q))*1000 for e1 in np.linspace(-2,2,81) for e2 in np.linspace(-2,2,81))
    rows.append((number,f'{bound:.2f} mm',f'{sampled:.2f} mm'))
table(['Destination','Linearized upper estimate','Largest sampled deviation'],rows,[100,195,175])
p('The nonlinear values are the largest distances on an 81 × 81 angular grid around each destination. They illustrate sensitivity under this model; they are not an exact continuous maximum and do not represent physical placement trials.')
sub('10.2 Interpretation')
p('No measured endpoint coordinates are available, so percentage agreement with the real arm cannot be calculated. The saved servo commands are usable for taught playback, while the Cartesian predictions depend on the assumed mounting convention. Linkage calibration, tool offset, backlash and rail zero may change the physical result.')

page();h('11. Component Connection Block Diagram')
p('The simplified diagrams separate power distribution from control wiring. The pin labels match the active Arduino Uno firmware. Both diagrams are also supplied as editable draw.io blocks.')
blue=colors.HexColor('#203C50')
from xml.etree.ElementTree import Element, SubElement, ElementTree
mxfile=Element('mxfile',host='app.diagrams.net')
def block_diagram(name,height,nodes,edges):
    drawing=Drawing(470,height)
    diagram=SubElement(mxfile,'diagram',name=name,id=name.replace(' ','-'))
    model=SubElement(diagram,'mxGraphModel',dx='1000',dy='800',grid='1',gridSize='10',page='1',pageWidth='827',pageHeight='1169')
    root=SubElement(model,'root');SubElement(root,'mxCell',id='0');SubElement(root,'mxCell',id='1',parent='0')
    for key,x,y,w,hh,lines,fill,stroke in nodes:
        drawing.add(Rect(x,y,w,hh,rx=4,ry=4,fillColor=colors.HexColor(fill),strokeColor=colors.HexColor(stroke),strokeWidth=1))
        for i,line in enumerate(lines):
            drawing.add(String(x+w/2,y+hh/2+(len(lines)-1)*5.5-i*11-2.5,line,fontName='SansBold' if i==0 else 'Sans',fontSize=8,textAnchor='middle',fillColor=blue))
        cell=SubElement(root,'mxCell',id=key,value='\n'.join(lines),style=f'rounded=1;whiteSpace=wrap;html=0;fillColor={fill};strokeColor={stroke};fontSize=12;',vertex='1',parent='1')
        SubElement(cell,'mxGeometry',x=str(x*1.5+40),y=str((height-y-hh)*1.5+40),width=str(w*1.5),height=str(hh*1.5),**{'as':'geometry'})
    for number,(source,target,points,label,at,color) in enumerate(edges):
        c=colors.HexColor(color)
        for (x1,y1),(x2,y2) in zip(points,points[1:]):drawing.add(Line(x1,y1,x2,y2,strokeColor=c,strokeWidth=1))
        (x1,y1),(x2,y2)=points[-2:];v=np.array([x2-x1,y2-y1],float);v/=np.linalg.norm(v);n=np.array([-v[1],v[0]]);tip=np.array([x2,y2])
        drawing.add(Polygon([*tip,*(tip-v*5+n*2),*(tip-v*5-n*2)],fillColor=c,strokeColor=c))
        if label:drawing.add(String(*at,label,fontName='Sans',fontSize=7,fillColor=c,textAnchor='middle'))
        cell=SubElement(root,'mxCell',id=f'edge{number}',value=label,style=f'edgeStyle=orthogonalEdgeStyle;rounded=0;html=0;endArrow=block;strokeColor={color};fontSize=11;',edge='1',parent='1',source=source,target=target)
        geom=SubElement(cell,'mxGeometry',relative='1',**{'as':'geometry'})
        if len(points)>2:
            array=SubElement(geom,'Array',**{'as':'points'})
            for x,y in points[1:-1]:SubElement(array,'mxPoint',x=str(x*1.5+40),y=str((height-y)*1.5+40))
    story.append(drawing)
sub('11.1 Power distribution')
block_diagram('Power distribution',230,[
('supply',180,180,110,42,['12V DC supply'],'#fff2cc','#d6b656'),
('buck',50,105,140,45,['Buck converter','12V input / 5V output'],'#fff2cc','#d6b656'),
('bridge',320,105,140,45,['L298N H bridge','12V at VM / common GND'],'#ffe6cc','#d79b00'),
('uno',0,10,90,48,['Arduino Uno','5V and GND'],'#dae8fc','#6c8ebf'),
('servos',105,10,105,48,['4 MG90S servos','5V and GND'],'#d5e8d4','#82b366'),
('encoder',225,10,105,48,['Encoder','5V and GND'],'#d5e8d4','#82b366'),
('motor',350,10,110,48,['DC motor','OUT1 and OUT2'],'#ffe6cc','#d79b00'),
],[
('supply','buck',[(180,201),(120,201),(120,150)],'12V',(143,209),'#b85450'),
('supply','bridge',[(290,201),(390,201),(390,150)],'12V',(343,209),'#b85450'),
('buck','uno',[(100,105),(100,80),(45,80),(45,58)],'5V',(55,85),'#9a7410'),
('buck','servos',[(120,105),(120,75),(157,75),(157,58)],'5V',(148,81),'#9a7410'),
('buck','encoder',[(140,105),(140,90),(277,90),(277,58)],'5V',(230,95),'#9a7410'),
('bridge','motor',[(405,105),(405,58)],'Motor power',(434,78),'#b85450'),
])
sub('11.2 Signals and Arduino pins')
block_diagram('Signals and pins',225,[
('pc',0,170,115,42,['Windows PC GUI','USB serial 115200'],'#dae8fc','#6c8ebf'),
('uno',0,75,115,65,['Arduino Uno','Control and feedback'],'#dae8fc','#6c8ebf'),
('servo',185,162,280,50,['4 servo signal inputs','Base D6 / Link 1 D9 / Link 2 D10 / Gripper D11'],'#d5e8d4','#82b366'),
('bridge',185,102,280,42,['L298N control inputs','ENA D5 / IN1 D4 / IN2 D7'],'#ffe6cc','#d79b00'),
('encoder',185,50,280,42,['Encoder feedback outputs','A to D2 / B to D3'],'#d5e8d4','#82b366'),
('switch',185,0,280,40,['Left home switch','NO to D8 / COM to GND'],'#f5f5f5','#666666'),
],[
('pc','uno',[(57,170),(57,140)],'USB',(79,151),'#6c8ebf'),
('uno','servo',[(115,128),(140,128),(140,187),(185,187)],'',(0,0),'#6c8ebf'),
('uno','bridge',[(115,114),(160,114),(160,123),(185,123)],'',(0,0),'#6c8ebf'),
('encoder','uno',[(185,71),(145,71),(145,95),(115,95)],'',(0,0),'#6c8ebf'),
('switch','uno',[(185,20),(132,20),(132,81),(115,81)],'',(0,0),'#6c8ebf'),
])
story.append(Spacer(1,8))
small('Figure 1. Simplified power and signal blocks. All supply negatives and component grounds share one common GND. USB carries commands and telemetry in both directions.')
(OUT/'Robotic_Arm_Connections.drawio').write_bytes(__import__('xml.etree.ElementTree',fromlist=['tostring']).tostring(mxfile,encoding='utf-8',xml_declaration=True))

page();h('12. Hardware System and Wiring')
p('A single 12V DC power supply feeds two branches. The first supplies the L298N H-bridge motor-power input, VM. The H-bridge switches this supply across OUT1 and OUT2 to drive the DC belt motor in either direction; ENA controls the motor PWM duty cycle.')
p('The second branch feeds a buck converter that steps 12V down to regulated 5V. This 5V rail supplies the Arduino Uno, the four MG90S servos and the motor encoder electronics. The motor and its encoder have different supply paths: motor power passes through the H-bridge, while the encoder takes regulated 5V directly from the buck converter.')
p('The Uno sends position signals to the four servos and direction/PWM signals to the H-bridge. Encoder channels A and B return rail-motion feedback to the Uno. The left home switch establishes the rail reference, and the PC GUI communicates with the Uno through USB serial.')
p('Connect all grounds together. The buck converter is specified in the project notes as 5V with at least 3A capacity. Servo current must come from this rail rather than through the Uno. Remove the L298N ENA jumper for D5 PWM control. When USB and external 5V are both connected, the board power arrangement must prevent USB backfeeding.')
table(['Connection','Active assignment','Function'],[
('Base / shoulder servo signals','D6 / D9','Position commands'),
('Reach / gripper servo signals','D10 / D11','Position commands'),
('L298N ENA / IN1 / IN2','D5 / D4 / D7','PWM speed and motor direction'),
('Encoder A / B','D2 / D3','Quadrature position feedback'),
('Left switch NO / COM','D8 / GND','Internal pull-up; pressed LOW'),
('PC connection','USB, 115200 baud','Commands and telemetry'),
('Uno, servo and encoder supply','Buck converter 5V / GND','Common ground throughout'),
('Motor supply','12V to L298N VM','Motor connected to OUT1/OUT2')],[155,145,170])
page();h('13. Operating Sequence and Implementation')
sub('13.1 Three block playback')
p('For each block, the GUI commands travel clearance, moves the belt to pickup, opens the gripper, lowers, closes and holds, then lifts. It returns to travel clearance before moving to the destination, lowers to place, opens the gripper, lifts and returns to travel clearance. Run All repeats this sequence for Blocks 1, 2 and 3.')
p('The GUI waits for controller completion messages between motion stages. Servo completion means the controller commanded trajectory has reached its target; there is no independent servo position or grip-success sensor in the active design. The encoder closes the rail position loop only.')
sub('13.2 Control implementation and theoretical comparison')
p('The physical firmware uses speed- and acceleration-limited servo position commands and a separate rail PID. The cubic trajectory and computed-torque simulation in Sections 6 to 8 are analytical comparisons, not firmware features. Their transfer time and tracking precision must not be used as measured cycle performance.')
sub('13.3 Evidence used in this revision')
p('Saved commands: coding/gui/calibration.json. Wiring and rates: coding/Code/RoboticArmController/config.h. Sequence and gripper overrides: coding/gui/arm_gui.py. EEPROM scope: coding/Code/RoboticArmController/saved_config.h. Link lengths and provisional mass assumptions are retained from the existing report.')
p('PCB design files are under pcb/arm robot; fabrication PDFs are under pcb/fab. Sections 14 and 15 reproduce the schematic, layout and 3D screenshots provided in pcb/photos. They document the design appearance; electrical continuity, pin correspondence and fabrication readiness require checks in the native KiCad files.')

page();h('14. PCB Schematic')
p('The supplied KiCad schematic screenshot groups the design into power input, Arduino, servo connectors, encoder and H-bridge connections. It shows how the controller interface board brings the power and signal connectors together.')
def photo(name,width=470):
    image=Image(str(ROOT/'pcb/photos'/name))
    image.drawWidth=width;image.drawHeight=image.imageHeight*width/image.imageWidth
    image.hAlign='LEFT';story.append(image);story.append(Spacer(1,8))
photo('PCB_Schematic.jpeg')
small('Figure 2. KiCad schematic overview, supplied screenshot captured on 1 December 2026. Source: pcb/photos/PCB_Schematic.jpeg.')
sub('14.1 Power and interface groups')
p('The power input group contains the 12V supply connection and buck-converter interface. The Arduino group provides the controller headers. The servo group brings out four signal, 5V and GND connections, while the encoder and H-bridge groups provide the rail feedback and drive interfaces.')
p('This screenshot is an overview. Open pcb/arm robot/arm robot.kicad_sch to inspect the original net labels and connections at full detail. The operational pin assignments remain listed in Section 12; the screenshot alone is not evidence that the PCB matches every firmware pin.')

page();h('15. PCB Layout and 3D View')
photo('PCB_Layout.jpeg')
small('Figure 3. PCB routing and connector layout in KiCad. The view shows the board outline, traces, Arduino header positions and external connection labels. Source: pcb/photos/PCB_Layout.jpeg.')
story.append(Spacer(1,8))
photo('PCB_3D_View.jpeg')
small('Figure 4. KiCad 3D rendering of the interface board. This is a design visualization, not a photograph of an assembled PCB. Source: pcb/photos/PCB_3D_View.jpeg.')
p('The screenshots are included at their supplied resolution. The editable PCB layout and schematic are provided with the submission, together with the custom libraries and fabrication PDF exports.')


def footer(canvas,doc):
    w,hp=doc.pagesize
    canvas.setStrokeColor(colors.HexColor('#C8D3D9'));canvas.setLineWidth(.5);canvas.line(52,42,w-52,42)
    canvas.setFont('Sans',7.3);canvas.setFillColor(colors.HexColor('#536572'))
    canvas.drawString(52,29,'TWO-LINK ARM  |  CALCULATED MODEL AND SAVED COMMANDS')
    canvas.drawRightString(w-52,29,f'{doc.page}')
    if doc.page>1:
        canvas.setFont('Sans',7);canvas.drawString(52,hp-31,'ROBOT CONTROL  /  KINEMATICS, DYNAMICS AND CONTROL')

pdf=OUT/'Two_Link_Robotic_Arm_Technical_Report.pdf'
doc=SimpleDocTemplate(str(pdf),pagesize=(595.2756,841.8898),rightMargin=52,leftMargin=52,topMargin=51,bottomMargin=57,title='Kinematic and Dynamic Analysis of a Two-Link Robotic Arm',author='Robotic Arm Project Team',subject='Saved three-block commands, conditional kinematics, ideal simulation and component connections')
doc.build(story,onFirstPage=footer,onLaterPages=footer)
print(json.dumps(stats,indent=2));print(pdf)
