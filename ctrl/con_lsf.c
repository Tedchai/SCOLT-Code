/******************************** con_lsf.c **********************************/
/* 本程序完成流化床锅炉送风系统的自动控制，调节一次总风门ao[0]、风室一次风门（ao[1-2]）、二次风总门ao[3]、二次风分门ao[4-5]的开度，控制炉床温度（内环）和烟气氧量（外环）。
   内环：炉床温度——fuzz0、pid0；外环：氧气氧量——fuzzy1、pid1；fuzzy——稳态，控制y的时间均值；pid——暂态，控制y的瞬时值；
   床温—氧量协调控制：司炉设定床温上限和氧量给定值SP1，床温的下限和给定值SP0由程序计算；
   用lcwd_state、O2_state、P2_state、P1_state分别代表床温状态、氧量状态、二次风压状态、一次风压状态，根据这些状态和风门的到限情况，计算出床温暂态、床温稳态、氧量暂态、氧量稳态，
   控制顺序为：床温暂态pid0→床温稳态fuzzy0→氧量暂态pid1→氧量稳态fuzzy1→床温氧量正常微调，得到一次风调节增量du1_tmp和二次风调节增量du1_tmp；
               再根据一次风压状态调节一次总风门和一次分风门；根据二次风压状态调节二次总风门和二次分风门； 
   AO[0-5]：0——回路引入，其它1-5由ids[1~4]引入。
   引入锅炉负荷和给煤量（或给煤机转速）作为风门开度的前馈补偿。
   引入一次风压信号，计算3个一次风门的动作逻辑。引入二次风压信号，计算3个二次风的动作逻辑。
   lsf_top_flag[0]：1——送风1到上限，不能再加；-1——送风1到下限，不能再减；0——送风1可以调节；100——一次风压低、一次风门到下限、总风门到上限，不能调节。
   lsf_top_flag[1]：1——送风2到上限，不能再加；-1——送风2到下限，不能再减；0——送风2可以调节；100——二次风压低、二次风门到下限、总风门到上限，不能调节。
   所有一次风门均投自动，则该回路即为自动状态。
*/
#include "proj.h"
void con_lsf(const short iloop,const short nao_num)
{
	static float e1_1,ud1_1,e0_1,ud0_1,fb0_1[2],fb1_1[2],spdq_his[dq_his_time],ao_his[6][fw_his_time],fw_his[6][fw_his_time];
	static float y0_his[o2_his_time],p1_his[o2_his_time],p2_his[o2_his_time],o2_his[o2_his_time],y0_run_l_1,y0_run_h_1;
    static short cont,cont1_zt,cont1_zt_1,cont0_zt,cont0_zt_1,cont_fjdl[2],cont_set_auto,cont_sf12,display_1,control_cw_fz,control_o2_fz;
	static short fw_erro_cont[6],y0_erro_cont,y1_erro_cont,ifb0_1[2],ifb1_1[2],cont_sfgz_gf2_1,lcwd_state_1,O2_state_1,sd_1[6],zd_num_1;
	
	float  e1,de1,e0,de0,fb[2],lcwd_mh,lcwd_ml;
	float  du_tmp,du1_tmp,du2_tmp,du[6],alfa[6],aa,bb,cc,dd,display,det_ao[6];
	short  ny0,ny1,pid_loop[2],fz_loop[2];
	short  nsp0,nsp1,nao[6],nma[6],sd[6],nfw[6],xz_xh,ids_xh;
	short  zd_num,ao_top[6],lsf_top_flag[6],cont_ao_ks[6],fjdl_top[2];
	short  i,j,k,time_fz0,time_fz1;
	short  nai_p1,     nai_p2,nfjdl1,nycfl;
	short  nai_p1_aver,nai_p2_aver,nai_y0_aver,nai_y1_aver;

	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	for(i=0;i<2;i++)fjdl_top[i]=0;
	for(i=0;i<6;i++){nao[i]=-1;nma[i]=-1;nfw[i]=-1;sd[i]=0;ao_top[i]=0;lsf_top_flag[i]=0;}

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<2;i++){
		fz_loop[i] =loop[iloop].nfzloop[i];         if(fz_loop[i] <0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//稳态无控制器
		pid_loop[i]=loop[iloop].npidloop[i];        if(pid_loop[i]<0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//暂态无控制器
	}
    if(nao_num!=6)                                                   {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数

	nao[0]=loop[iloop].nao;if(nao[0]<0 || (nao[0]+nao_num-1)>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO点序号
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)     {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;              if(ny1<0   || ny1>=ai_num)     {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset;if(nsp0<0  || nsp0>=sp_num)    {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp1=aipoint[ny1].nSPPacketOffset;if(nsp1<0  || nsp1>=sp_num)    {loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	xz_xh=loop[iloop].nxz;              if(xz_xh<0  || xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;          if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号

	for(i=0;i<5;i++){
		j=ids[ids_xh].PointID[i];
		if(type_ao==ids[ids_xh].PointType[i] && j>=0 && j<(ao_num-1))nao[i+1]=j;
	}
	
	if(nao[3]<0 || nao[3]>=ao_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}//二次风总门AO点序号

	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(nao[i]>=0){
			nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		    nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		    sd[i]=MA[nma[i]];
		    if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，  AO跟踪阀位
		    else                 zxq->fdao[nao[i]]=0.0;                //执行器非点动，脉冲输出清零 

		    if(auto_flag==sd[i])zd_num++;
		
		    du[i]=0.0;

		    if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		    else                       fw_erro_cont[i]=0;
		    if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;

		    ao_his[i][0]=aopoint[nao[i]].av;
		    fw_his[i][0]=aipoint[nfw[i]].av;
		}
		else{
			fw_erro_cont[i]=0;
			ao_his[i][0]=0.0;
			fw_his[i][0]=0.0;
		}
	}
	
	y0_his[0]=aipoint[ny0].av;
	o2_his[0]=aipoint[ny1].av;
	
	if(aipoint[ny0].nRet!=0)y0_erro_cont++;
	else                    y0_erro_cont=0;
	if(y0_erro_cont>100)    y0_erro_cont=100;
	
	if(aipoint[ny1].nRet!=0)y1_erro_cont++;
	else                    y1_erro_cont=0;
	if(y1_erro_cont>100)    y1_erro_cont=100;

	j=ids[ids_xh].PointID[5];
	if(type_ai==ids[ids_xh].PointType[5] && j>=0 && j<ai_num){nai_p1=j; p1_his[0]=aipoint[nai_p1].av;}
	else                                                     {nai_p1=-1;p1_his[0]=0.0;}
	j=ids[ids_xh].PointID[6];
	if(type_ai==ids[ids_xh].PointType[6] && j>=0 && j<ai_num){nai_p2=j; p2_his[0]=aipoint[nai_p2].av;}
	else                                                     {nai_p2=-1;p2_his[0]=0.0;}
	
	j=ids[ids_xh].PointID[7];
	if(type_ai==ids[ids_xh].PointType[7] && j>=0 && j<ai_num)nai_p1_aver=j;
	else                                                     nai_p1_aver=-1;
	j=ids[ids_xh].PointID[8];
	if(type_ai==ids[ids_xh].PointType[8] && j>=0 && j<ai_num)nai_p2_aver=j;
	else                                                     nai_p2_aver=-1;
	
	nai_y0_aver=ids[ids_xh].PointID[9]; if(type_ai!=ids[ids_xh].PointType[9]  || nai_y0_aver<0 || nai_y0_aver>=ai_num){loop[iloop].wCutWarn=109;loop_call[iloop]=0;return;}
	
	nai_y1_aver=ids[ids_xh].PointID[19];if(type_ai!=ids[ids_xh].PointType[19] || nai_y1_aver<0 || nai_y1_aver>=ai_num){loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}
	
	if(nai_p1_aver>=0 && nai_p1>=0)aipoint[nai_p1_aver].nRet=aipoint[nai_p1].nRet;
	if(nai_p2_aver>=0 && nai_p2>=0)aipoint[nai_p2_aver].nRet=aipoint[nai_p2].nRet;
	aipoint[nai_y0_aver].nRet=aipoint[ny0].nRet;
	aipoint[nai_y1_aver].nRet=aipoint[ny1].nRet;

	//一次风机电流到限判断
	j=ids[ids_xh].PointID[10];
	if(type_ai==ids[ids_xh].PointType[10] && j>=0 && j<ai_num){
		nfjdl1=j;
		aa=xz[xz_xh].xz[9]; aa=max(0.0,aa); aa=min(5.0,aa);
		if(aipoint[j].av>(ai_run_h[j]-aa))fjdl_top[0]= 1;
		if(aipoint[j].av<(ai_run_l[j]+aa))fjdl_top[0]=-1;
	}
	else nfjdl1=-1;

	//一次风量到限判断
	j=ids[ids_xh].PointID[11];
	if(type_ai==ids[ids_xh].PointType[11] && j>=0 && j<ai_num){
		nycfl=j;
		if(aipoint[j].av>(0.95*ai_run_h[j]))fjdl_top[0]= 1;
		if(aipoint[j].av<(1.06*ai_run_l[j]))fjdl_top[0]=-1;
	}
	else nycfl=-1;


	if(cont>0)    cont--;
	if(cont1_zt>0)cont1_zt--;
	if(cont1_zt<0)cont1_zt++;
	if(cont0_zt>0)cont0_zt--;
	if(cont0_zt<0)cont0_zt++;
	if(cont_set_auto>0)cont_set_auto--;
	if(cont_sf12>0)cont_sf12--;
	if(cont_sf12<0)cont_sf12++;
	for(i=0;i<2;i++){
		if(cont_fjdl[i]>0)cont_fjdl[i]--;
		if(cont_fjdl[i]<0)cont_fjdl[i]++;
	}

	if(control_cw_fz>0)control_cw_fz--;
	if(control_cw_fz<0)control_cw_fz++;
	if(control_o2_fz>0)control_o2_fz--;
	if(control_o2_fz<0)control_o2_fz++;


	time_fz0=(short)max(0,fzloop[fz_loop[0]].fzst[8]);
	time_fz1=(short)max(0,fzloop[fz_loop[1]].fzst[8]);
	
	//计算内环输出补偿：
	fb[0]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
	    if(j>=0 && j<ai_num){
		    if(ifb0_1[i]!=j)fb0_1[i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb0_1[i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb[0]=fb[0]+aa*looppara[iloop].fb0[i];
		    fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
		ifb0_1[i]=j;
	}

	//计算外环输出补偿：
	fb[1]=0.0;
	j=loop[iloop].nb1[0];//给粉机平均转速 → 送风门开度前馈
	if(j>=0 && j<ai_num){
		if(ifb1_1[0]!=j)fb1_1[0]=aipoint[j].av;//初次加入前馈，无扰
		aa=aipoint[j].av-fb1_1[0];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && cont_sfgz_gf1!=0)fb[1]=fb[1]+aa*looppara[iloop].fb1[0];
		fb1_1[0]=aipoint[j].av;
	}
	else fb1_1[0]=0.0;
	ifb1_1[0]=j;

	j=loop[iloop].nb1[1];//负荷给定 → 送风门开度前馈
	if(j>=0 && j<ai_num){
		k=aipoint[j].nSPPacketOffset;
		if(k>=0 || k<sp_num)aa=SP[k];
		else                aa=aipoint[j].av;
		for(i=dq_his_time-1;i>0;i--){
			if(getfirstcall_con() || ifb1_1[1]!=k)spdq_his[i]=aa;
		    else                                  spdq_his[i]=spdq_his[i-1];
		}
		spdq_his[0]=aa;
		ifb1_1[1]=k;

		aa=0.0;
		if(cont_sfgz_gf2>=0){
			if(1==(short)xz[xz_xh].xz[8] && gf_zhuqll_mod!=gf_control_mod && 1==gf_loop_auto)aa=spdq_his[0]-spdq_his[1];
			else if(cont_sfgz_gf2>0){
				aa=spdq_his[0]-spdq_his[1];
				if(cont_sfgz_gf2_1==0 && cont_sfgz_gf2==wr_dy_time){
					i=(short)min(wr_dy_time,dq_his_time-1);
					aa=spdq_his[0]-spdq_his[i];
				}
			}
		}
		fb[1]=fb[1]+aa*looppara[iloop].fb1[1];
	}
	else ifb1_1[1]=-10;

	//计算床温运行上、下限
	if(fabs(ai_run_l[ny0]-y0_run_l_1)>0.0001){//调整下限
		if(ai_run_h[ny0]<(ai_run_l[ny0]+xz[xz_xh].xz[0]))ai_run_h[ny0]=ai_run_l[ny0]+xz[xz_xh].xz[0];
	}
	if(fabs(ai_run_h[ny0]-y0_run_h_1)>0.0001){//调整上限
		if(ai_run_l[ny0]>(ai_run_h[ny0]-xz[xz_xh].xz[0]))ai_run_l[ny0]=ai_run_h[ny0]-xz[xz_xh].xz[0];
	}
	
	//计算炉床温度状态
	aa=fzloop[fz_loop[0]].fzst[4]+(fzloop[fz_loop[0]].fzst[4]-fzloop[fz_loop[0]].fzst[3])/2.0;
	bb=fzloop[fz_loop[0]].fzst[1];
	if(     aipoint[ny0].av>(ai_run_h[ny0]+aa))lcwd_state= 3;//高高，pid调节
	else if(aipoint[ny0].av> ai_run_h[ny0]    )lcwd_state= 2;//高  ，fuzzy调节 
	else if(aipoint[ny0].av>(ai_run_h[ny0]-bb))lcwd_state= 1;//较高，配合o2控制
	else if(aipoint[ny0].av>(ai_run_l[ny0]+bb))lcwd_state= 0;
	else if(aipoint[ny0].av> ai_run_l[ny0]    )lcwd_state=-1;//较低，配合o2控制
	else if(aipoint[ny0].av>(ai_run_l[ny0]-aa))lcwd_state=-2;//低  ，fuzzy调节 
	else                                       lcwd_state=-3;//低低，pid调节 
	lcwd_mh=ai_run_h[ny0]-fzloop[fz_loop[0]].fzst[3];
	lcwd_ml=ai_run_l[ny0]+fzloop[fz_loop[0]].fzst[4];
	if(0==(short)xz[xz_xh].xz[1]){
		SP[nsp0]=aipoint[ny0].av;
		SP[nsp0]=min(SP[nsp0],ai_run_h[ny0]);
	    SP[nsp0]=max(SP[nsp0],ai_run_l[ny0]);
	}
	
	//计算外环偏差
	e0=SP[nsp0]-aipoint[ny0].av;//炉床温度
	e1=SP[nsp1]-aipoint[ny1].av;//烟气氧量

	//计算o2状态
	if(     e1<-xz[xz_xh].xz[10])          O2_state= 2;//高高
	else if(e1<-fzloop[fz_loop[1]].fzst[0])O2_state= 1;//较高
	else if(e1< fzloop[fz_loop[1]].fzst[0])O2_state= 0;//合适
	else if(e1< xz[xz_xh].xz[11])          O2_state=-1;//较低
	else                                   O2_state=-2;//低低

	//计算p1状态
	if(nai_p1>=0){
		aa=0.25*(ai_run_h[nai_p1]-ai_run_l[nai_p1]);
	    if(     aipoint[nai_p1].av>(ai_run_h[nai_p1]+aa))P1_state=2; //高高
	    else if(aipoint[nai_p1].av> ai_run_h[nai_p1]    )P1_state=1; //高  
	    else if(aipoint[nai_p1].av> ai_run_l[nai_p1]    )P1_state=0; //适中
	    else if(aipoint[nai_p1].av>(ai_run_l[nai_p1]-aa))P1_state=-1;//低  
	    else                                             P1_state=-2;//低低
	}
	else P1_state=0; 
	
	//计算p2状态
	if(nai_p2>=0){
		aa=0.25*(ai_run_h[nai_p2]-ai_run_l[nai_p2]);
	    if(     aipoint[nai_p2].av>(ai_run_h[nai_p2]+aa))P2_state=2; //高高
	    else if(aipoint[nai_p2].av> ai_run_h[nai_p2]    )P2_state=1; //高  
	    else if(aipoint[nai_p2].av> ai_run_l[nai_p2]    )P2_state=0; //适中
	    else if(aipoint[nai_p2].av>(ai_run_l[nai_p2]-aa))P2_state=-1;//低  
	    else                                             P2_state=-2;//低低
	}
	else P2_state=0;


	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(j=0;j<o2_his_time;j++){
			y0_his[j]=y0_his[0];
			o2_his[j]=o2_his[0];
			p1_his[j]=p1_his[0];
			p2_his[j]=p2_his[0];
		}
		
		for(i=0;i<nao_num;i++){
			if(nao[i]>=0){
				if(zxq->zxqdd[nao[i]])aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，AO跟踪阀位
			    zxq->fdao[nao[i]]=0.0;
			}
			sd_1[i]=sd[i];
			for(j=0;j<fw_his_time;j++){
			    ao_his[i][j]=ao_his[i][0];
				fw_his[i][j]=fw_his[i][0];
			}
		}
		
		e0_1=e0;
		ud0_1=0.0;
		cont0_zt=0;
		cont0_zt_1=cont1_zt;
		
		cont=1;
		e1_1=e1;
		ud1_1=0.0;
		cont1_zt=0;
		cont1_zt_1=cont1_zt;
		cont_sfgz_gf2_1=cont_sfgz_gf2;
		
		zd_num_1=zd_num;
		cont_set_auto=5;

		y0_run_h_1=ai_run_h[ny0];
		y0_run_l_1=ai_run_l[ny0];

		for(i=0;i<2;i++)cont_fjdl[i]=0;
        cont_sf12=0;
	    display_1=0;
		control_cw_fz=0;
		control_o2_fz=0;
		return;
	}

	
	de0=-(y0_his[0]-y0_his[30]);
	de1=-(o2_his[0]-o2_his[30]);

	//计算ai的时间平均值
	aa=0.0;
    k=(short)min(xz[xz_xh].xz[2],o2_his_time);k=max(1,k);
	for(j=0;j<k;j++)aa=aa+y0_his[j];     //炉床温度
	aipoint[nai_y0_aver].av=aa/k;

	aa=0.0;
    k=(short)min(xz[xz_xh].xz[3],o2_his_time);k=max(1,k);
	for(j=0;j<k;j++)aa=aa+o2_his[j];     //烟气氧量
	aipoint[nai_y1_aver].av=aa/k;
	
	aa=0.0;
    k=(short)min(xz[xz_xh].xz[4],o2_his_time);k=max(1,k);
	for(j=0;j<k;j++)aa=aa+p1_his[j];     //一次风压
	if(nai_p1_aver>=0)aipoint[nai_p1_aver].av=aa/k;

	aa=0.0;
    k=(short)min(xz[xz_xh].xz[5],o2_his_time);k=max(1,k);
	for(j=0;j<k;j++)aa=aa+p2_his[j];     //二次风压
	if(nai_p2_aver>=0)aipoint[nai_p2_aver].av=aa/k;

	//计算回路手自动
	//计算一、二次风门之间的联锁
	if(first_call_con_1<2){
		if(1==(short)xz[xz_xh].xz[27] && (0==(short)xz[xz_xh].xz[1] || 100==(short)xz[xz_xh].xz[1])){
			if(0==(sd_1[0]+sd_1[3]) && 1==(sd[0]+sd[3])){sd[0]=auto_flag;sd[3]=auto_flag;}//一、二次风总门同时投自动
			if(2==(sd_1[0]+sd_1[3]) && 1==(sd[0]+sd[3])){sd[0]=manu_flag;sd[3]=manu_flag;}//一、二次风总门同时切自动
		}

		if(manu_flag==yf_loop_auto){//引风切手动,联锁所有风门切手动
			for(i=0;i<nao_num;i++){
				if(auto_flag==sd[i]){sd[i]=manu_flag; loop[iloop].wCutWarn=63;}
			}
		}
	    if(manu_flag==sd[0]){//一次总风门手动，联锁一次分风门切手动
			if(auto_flag==sd[1]){sd[1]=manu_flag; loop[iloop].wCutWarn=61;}
			if(auto_flag==sd[2]){sd[2]=manu_flag; loop[iloop].wCutWarn=62;}
		}
		if(manu_flag==sd[3]){//二次总风门手动，联锁一次总风门、二次分风门切手动
			if(auto_flag==sd[4]){sd[4]=manu_flag; loop[iloop].wCutWarn=64;}
			if(auto_flag==sd[5]){sd[5]=manu_flag; loop[iloop].wCutWarn=65;}
	    }
	}

	if(zd_num>zd_num_1)cont_set_auto=5;
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;//执行器点动控制
			//执行器故障
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(0==cont_set_auto && fabs(fw_his[i][2]-fw_his[i][0])>looppara[iloop].fDifferFw){ //阀位跳变
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=21;
			}
			else if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//|AO-FW|越限，切手动
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=22;
			}
			if((ai_run_h[nfw[i]]-ai_run_l[nfw[i]])<5.0){//阀位运行上限设置错误
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}
			
			//内环故障
			if(y0_erro_cont>10 || -56==aipoint[ny0].nRet){//内环信号y0故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=30;
			}
			else if(fabs(e0)>looppara[iloop].fDifferInner){//内环e0越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=31;
			}
			
			//外环故障
			if(y1_erro_cont>5 || -56==aipoint[ny1].nRet){//外环信号AI故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=40;
			}
			else if(fabs(SP[nsp1]-aipoint[ny1].av)>looppara[iloop].fDifferOuter){//外环e1越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=41;
			}
		}
		if(sd[i]==auto_flag)zd_num++;
	}

//	if(0==(short)xz[xz_xh].xz[1] || 100==(short)xz[xz_xh].xz[1])sf_loop_auto=sd[0]*sd[3];
//	else                                                        sf_loop_auto=(short)min(1,(sd[0]+sd[3]));
	sf_loop_auto=(short)min(1,(sd[0]+sd[3]));

    if(0==sd[0])control_cw_fz=0;
	if(0==sd[3])control_o2_fz=0;

    //计算风门到限情况
	j=(short)min(3*time_fz0,(fw_his_time-1));
	for(i=0;i<nao_num;i++){
		det_ao[i]=0.0;
		ao_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao[i]].av>(ai_run_h[nfw[i]]-0.1))ao_top[i]= 1;
			if(aopoint[nao[i]].av<(ai_run_l[nfw[i]]+0.1))ao_top[i]=-1;
	        det_ao[i]=aopoint[nao[i]].av-ao_his[i][j];
		}
	}
	
	//若一次风机电流到限，则对应风门AO到限
	for(i=0;i<3;i++){
		if(auto_flag==sd[i]){
			if(fjdl_top[0]>0)ao_top[i]= 1;
			if(fjdl_top[0]<0)ao_top[i]=-1;
		}
	}
	
	//一次风门调节速度限制
	if(auto_flag==sd[0]){
		if(det_ao[0]> xz[xz_xh].xz[7] && ao_top[0]==0)ao_top[0]= 1;
		if(det_ao[0]<-xz[xz_xh].xz[7] && ao_top[0]==0)ao_top[0]=-1;
	}

    
	//计算一次风到限情况
	lsf_top_flag[0]=0;
	if(P1_state>=0)lsf_top_flag[0]=ao_top[0];//一次风压不低，下一次风门始终全开
	else{                                    //一次风压  低，减一次风时先减下一次风，后减总一次风；加一次风时，先加总一次风，后加下一次风
		if(ao_top[0]== 1)                                  lsf_top_flag[0]=  1;//不能增
		if(ao_top[1]==-1 && ao_top[2]==-1)                 lsf_top_flag[0]= -1;//不能减
		if(ao_top[0]== 1 && ao_top[1]==-1 && ao_top[2]==-1)lsf_top_flag[0]=100;//不可调
	}
	
	//计算二次风到限情况
	lsf_top_flag[1]=0;
	if(P2_state>=0)lsf_top_flag[1]=ao_top[3];//二次风压不低，分二次风门始终全开
	else{                                    //二次风压  低，减二次风时先减分二次风，后减总二次风；加二次风时，先加总二次风，后加分二次风
		if(ao_top[3]== 1)                                  lsf_top_flag[1]=  1;//不能增
		if(ao_top[4]==-1 && ao_top[5]==-1)                 lsf_top_flag[1]= -1;//不能减
		if(ao_top[3]== 1 && ao_top[4]==-1 && ao_top[5]==-1)lsf_top_flag[1]=100;//不可调
	}

	sf_top_flag=lsf_top_flag[1];
	if( 1==sf_top_flag && lcwd_state>-1 && lsf_top_flag[0]< 1)sf_top_flag=0;
	if(-1==sf_top_flag && lcwd_state< 1 && lsf_top_flag[0]>-1 && lsf_top_flag[0]!=100)sf_top_flag=0;
 
	//计算床温暂态:
	k=(short)max(1,pidloop[pid_loop[0]].pid[1]);
	if((lcwd_state>= 3 || ( 2==lcwd_state && -de0> xz[xz_xh].xz[6])) && lsf_top_flag[0]<=0)cont0_zt= 3*k;//床温高高或高上升快，快速加风
	if((lcwd_state<=-3 || (-2==lcwd_state && -de0<-xz[xz_xh].xz[6])) && lsf_top_flag[0]>=0)cont0_zt=-3*k;//床温低低或低下降快，快速减风
	if(cont0_zt>0 && lcwd_state<=0)cont0_zt=0;
	if(cont0_zt<0 && lcwd_state>=0)cont0_zt=0;
	if(1==(short)xz[xz_xh].xz[1]){cont0_zt=1;cont0_zt_1=1;O2_state=0;}//床温暂态参数整定
	if(2==(short)xz[xz_xh].xz[1]){cont0_zt=0;cont0_zt_1=0;O2_state=0;}//床温稳态参数整定
	if(manu_flag==sd[0])cont0_zt=0;
    if(cont0_zt!=0 && 0==cont0_zt_1){//床温初次进入暂态，阶跃调节AO
		if(cont<(short)(0.5*time_fz0) && cont>1)bb=0.0;
		else                                    bb=0.5;
		e0_1=bb*e0;
		cont=0;
	}
    if(0==cont0_zt)e0=SP[nsp0]-aipoint[nai_y0_aver].av;//稳态，控制床温平均值

	//计算氧量暂态:
	k=(short)max(1,pidloop[pid_loop[1]].pid[1]);
	if(0==cont1_zt && ((O2_state>= 2 && sf_top_flag!=-1) || (O2_state<=-2 && sf_top_flag!= 1 && yf_fh<95.0)))cont1_zt=3*k;//氧量高高或低低
	if(cfb_dm_flag>0 && yf_fh<95.0)cont1_zt=(short)max(2*k,cont1_zt);//给煤机发生断煤，氧量快速调节
 	if(3==(short)xz[xz_xh].xz[1]){cont0_zt=0;lcwd_state=0;SP[nsp0]=aipoint[ny0].av; cont1_zt=1;cont1_zt_1=1;}//氧量暂态参数整定
	if(4==(short)xz[xz_xh].xz[1]){cont0_zt=0;lcwd_state=0;SP[nsp0]=aipoint[ny0].av; cont1_zt=0;cont1_zt_1=0;}//氧量稳态参数整定
	
	//氧量稳定，取消暂态调节，2018-12-20吉化
	if(fabs(e1)<fzloop[fz_loop[1]].fzst[0] && fabs(de1)<(0.5*fzloop[fz_loop[1]].fzst[5]) && cont1_zt>1)cont1_zt=0;

    if(0==cont1_zt)e1=SP[nsp1]-aipoint[nai_y1_aver].av;    //稳态，控制氧量平均值

	//自动模拟实验，AO到限，改变SP值，重复运行
	if(auto_test>=1 && 100==(short)xz[xz_xh].xz[1]){
		fb[0]=0.0;
		if( 1==ao_top[0]){ai_run_l[ny0]=ai_run_l[ny0]+(fzloop[fz_loop[0]].fzst[0]+fzloop[fz_loop[0]].fzst[1])/2.0;}//一次风到上限，提高床温运行下限（上限也同时被提高）
		if(-1==ao_top[0]){ai_run_h[ny0]=ai_run_h[ny0]-(fzloop[fz_loop[0]].fzst[0]+fzloop[fz_loop[0]].fzst[1])/2.0;}//一次风到下限，降低床温运行上限（上限也同时被提高）
		if( 1==ao_top[3]){SP[nsp1]=aipoint[ny1].av   -(fzloop[fz_loop[1]].fzst[0]+fzloop[fz_loop[1]].fzst[1])/2.0;}//二次风到上限，降低氧量给定值
		if(-1==ao_top[3]){SP[nsp1]=aipoint[ny1].av   +(fzloop[fz_loop[1]].fzst[0]+fzloop[fz_loop[1]].fzst[1])/2.0;}//二次风到下限，提高氧量给定值
	}

	//根据氧量状态，计算fb值
	if((O2_state>= 2 || (O2_state>=0 && -de1> fzloop[fz_loop[1]].fzst[7])) && fb[1]> 0.0001)fb[1]=0.0;//氧量高或氧量上升快，取消增负荷补偿
	if((O2_state<=-2 || (O2_state<=0 && -de1<-fzloop[fz_loop[1]].fzst[7])) && fb[1]<-0.0001)fb[1]=0.0;//氧量低或氧量下降快，取消减负荷补偿

	//自动控制循环体    
	du_tmp=0.0;du1_tmp=0;du2_tmp=0.0;display=0;//调节增量，一次风增量，二次风增量
	if(auto_flag==sf_loop_auto){//回路为自动状态
		if(1==sd[0] && 
			(cont0_zt!=0 || (2==lcwd_state && lsf_top_flag[0]<=0) || (-2==lcwd_state && lsf_top_flag[0]>=0 && lsf_top_flag[0]!=100) || 2==(short)xz[xz_xh].xz[1])){//床温超限，控制床温
			cont1_zt=0;
			if(display_1>2 || display_1<1)cont=0;
			if(cont0_zt!=0){//床温暂态——PID
			    display=1;
				if(0==cont){
			        cont=(short)max(1,pidloop[pid_loop[0]].pid[4]);
			        du_tmp=pid(
			   		          pidloop[pid_loop[0]].pid[0],pidloop[pid_loop[0]].pid[1],
			                  pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
			                  pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
			                  pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
			                  pidloop[pid_loop[0]].pid[8],&e0, &e0_1, &ud0_1);
			    }
			}
			else{//床温稳态——fuzzy
			    display=2;
				if(0==cont && 0==control_cw_fz){
			        du_tmp=fuzzy(fz_loop[0], e0, de0);
					if(fabs(du_tmp)>0.00001){cont=time_fz0;control_cw_fz=time_fz0;}
			        else                    cont=0;
				}
			}
			du1_tmp=du_tmp;
			//二次风协调自动
			if(1==sd[3]){
				if(du1_tmp>0.00001){                   //加一次风
					if(O2_state>0 )du2_tmp=-2.0*du_tmp;//氧量高，大减二次风
				    if(0==O2_state)du2_tmp=-1.0*du_tmp;//氧量中，中减二次风
			    }
			    else if(du1_tmp<-0.00001){             //减一次风
				    if(O2_state<0 )du2_tmp=-2.0*du_tmp;//氧量低，大加二次风
				    if(0==O2_state)du2_tmp=-1.0*du_tmp;//氧量高，中加二次风
			    }
		        du2_tmp=max(1.0,xz[xz_xh].xz[14])*du2_tmp;//调节同等风量情况下，二次风门与一次风门的配合
			}
		}
		else if(1==sd[3] && (cont1_zt!=0 || fabs(O2_state)>0 || 4==(short)xz[xz_xh].xz[1])){//氧量超限，控制氧量
			if(display_1>4 || display_1<3)cont=0;
			if(cont1_zt!=0 && 0==cont1_zt_1){//初次进入暂态，阶跃调节AO
				if(cont<(short)(time_fz1/3.0) && cont>1)bb=0.0;
			    else                                    bb=0.5;
			    e1_1=bb*e1;
			    cont=0;
			}
			if(cont1_zt!=0){//氧量暂态，PID控制
			    display=3;
				if(0==cont){
					cont=(short)max(1,pidloop[pid_loop[1]].pid[4]);
		            du_tmp=pid(
		    	               pidloop[pid_loop[1]].pid[0],pidloop[pid_loop[1]].pid[1],
			                   pidloop[pid_loop[1]].pid[2],pidloop[pid_loop[1]].pid[3],
			                   pidloop[pid_loop[1]].pid[4],pidloop[pid_loop[1]].pid[5],
			                   pidloop[pid_loop[1]].pid[6],pidloop[pid_loop[1]].pid[7],
			                   pidloop[pid_loop[1]].pid[8],&e1, &e1_1, &ud1_1);
				}
			}
			else{//氧量稳态，fuzzy控制 
			    display=4;
				if(0==cont && 0==control_o2_fz){
					du_tmp=fuzzy(fz_loop[1], e1, de1);
					if(fabs(du_tmp)>0.00001){cont=time_fz1; control_o2_fz=time_fz1;}
			        else                    cont=0;
				}
			}
		    //一次风协调自动
			if(1==sd[0]){
				if(du_tmp>0.00001){//加风
					if(lcwd_state>0){//床温高
						if(lsf_top_flag[0]<1)du1_tmp=du_tmp;//先加一次风
					    else                 du2_tmp=du_tmp;//后加二次风
				    }
				    else if(0==lcwd_state){//床温中
					    if(     lsf_top_flag[1]<1)du2_tmp=du_tmp;//先加二次风 
					    else if(lsf_top_flag[0]<1)du1_tmp=du_tmp;//后加一次风
				    }
				    else{//床温低 
					    if(lsf_top_flag[0]>-1){du1_tmp=-0.5*du_tmp;du2_tmp=1.5*du_tmp;}//少减一次风, 多加二次风
					    else                   du2_tmp=du_tmp;                         //一次次风全关，加二次风
				    }
			    }
			    else if(du_tmp<-0.00001){//减风
				    if(lcwd_state>0){//床温高
					    if(lsf_top_flag[0]<1){du1_tmp=-0.5*du_tmp;du2_tmp=1.5*du_tmp;}//少加一次风，多减二次风
					    else                  du2_tmp=du_tmp;                         //一次次风全开，减二次风
				    }
				    else if(0==lcwd_state){//床温中
					    if(     lsf_top_flag[1]>-1)                         du2_tmp=du_tmp;//先减二次风
					    else if(lsf_top_flag[0]!=-1 && lsf_top_flag[0]!=100)du1_tmp=du_tmp;//后减一次风
				    }
				    else{//床温低
					    if(lsf_top_flag[0]>-1)du1_tmp=du_tmp;//先减一次风
					    else                  du2_tmp=du_tmp;//后减二次风 
				    }
				}
			    du1_tmp=du1_tmp/max(1.0,xz[xz_xh].xz[14]);//调节同等风量情况下，一次风门与二次风门的配合
			}
			else du2_tmp=du_tmp;
			
		}
		else if(2==(sd[0]+sd[1])){//床温、氧量均符合要求，微调指标
			display=5;
			if(0==cont && fabs(lcwd_state)!=0){
				cont=(short)max(time_fz0,time_fz1);
				du_tmp=fzloop[fz_loop[0]].fz[0][3];
				if(lcwd_state>0){du1_tmp= du_tmp;  du2_tmp=-du_tmp*max(1.0,xz[xz_xh].xz[14]);}//床温高，加一次风，减二次风
				if(lcwd_state<0){du1_tmp=-du_tmp;  du2_tmp= du_tmp*max(1.0,xz[xz_xh].xz[14]);}//床温低，减一次风，加二次风
			}
		}
		
		//前馈控制
		bb=fb[0]+fb[1];
		aa=bb/max(1.0,xz[xz_xh].xz[14]);
		if(fabs(bb)>0.001){
			if(bb>0.001){//加风
			    display=10+display;
				if(1==sd[0] && lcwd_state>=2 && lsf_top_flag[0]<1)du1_tmp=du1_tmp+aa;//床温高高，加一次风
				else if(1==sd[3])                                 du2_tmp=du2_tmp+bb;
			}
			if(bb<-0.001){//减风
			    display=20+display;
				if(1==sd[0] && lcwd_state<=-2 && lsf_top_flag[0]!=-1 && lsf_top_flag[0]!=100)du1_tmp=du1_tmp+aa;//床温低低，减一次风
				else if(1==sd[3])                                                            du2_tmp=du2_tmp+bb;
			}
		}

		//一、二次风的配合：尽量保持最低流化风量运行，以便降低磨损；二次风不够用时，开一次风AO补充氧量
		if(0==cont_sf12 && 2==(sd[0]+sd[3]) && (short)xz[xz_xh].xz[1]!=100 && 0==cont0_zt && 0==cont1_zt){
			//二次风到上限、床温不低、一次风AO可开，开一次风
		    if(1==lsf_top_flag[1] && aipoint[ny0].av>lcwd_ml && lsf_top_flag[0]<1){
				cont_sf12=time_fz1;
			    du1_tmp=du1_tmp+1.5;
			    du2_tmp=du2_tmp-1.5*xz[xz_xh].xz[14];
			}
		    
			//二次风到下限或ao<50、床温不高、一次风AO可关，关一次风
			aa=min(50,(ai_run_h[nfw[3]]-10.0));
		    if((-1==lsf_top_flag[1] || aopoint[nao[3]].av<aa) && aipoint[ny0].av<lcwd_mh && lsf_top_flag[0]!=-1 && lsf_top_flag[0]!=100){
				cont_sf12=time_fz1;
                aa=0.5;
			    du1_tmp=du1_tmp-aa;                 //微调一次风
			    du2_tmp=du2_tmp+aa*xz[xz_xh].xz[14];//补偿二次风
			}
		}

		if(lsf_top_flag[0]==100)du1_tmp=0.0;
		if(lsf_top_flag[1]==100)du2_tmp=0.0;
	}
	else{ //回路为手动控制状态
		cont=0;
//      SP[nsp0]=aipoint[ny0].av;
		e0_1=e0;
		ud0_1=0.0;
		cont0_zt=0;
		
//      SP[nsp1]=aipoint[ny1].av;
		e1_1=e1;
		ud1_1=0.0;
		cont1_zt=0;
		for(i=0;i<2;i++)cont_fjdl[i]=0;
        cont_sf12=0;
	}


	//计算各一次风门du[0-2]
	if(3==(sd[0]+sd[1]+sd[2])){
		if(du1_tmp>0.0){//加一次风
			if(ao_top[1]>0 && ao_top[2]>0)du[0]=du1_tmp;//下一次风门全开，开总一次风门
			else{
				if(P1_state>0)     {du[1]=0.5*du1_tmp;du[2]=0.5*du1_tmp;}                    //压力高，开下一次风门
				else if(P1_state<0) du[0]=du1_tmp;                                           //压力低，开总一次风门
		        else               {du[0]=0.5*du1_tmp;du[1]=0.25*du1_tmp;du[2]=0.25*du1_tmp;}//压力中，配合开3个一次风门
		    }
		}
		else{           //减一次风
			if(ao_top[0]<0)        {du[1]=0.5*du1_tmp;du[2]=0.5*du1_tmp;}//总一次风门全关，关下一次风门
			else{
				if(P1_state>0)      du[0]=du1_tmp;                                           //压力高，关总一次风门
				else if(P1_state<0){du[1]=0.5*du1_tmp;du[2]=0.5*du1_tmp;}                    //压力低，关下一次风门
				else               {du[0]=0.5*du1_tmp;du[1]=0.25*du1_tmp;du[2]=0.25*du1_tmp;}//压力中，配合关3个一次风门
			}
		}
	}
	else du[0]=du1_tmp;
	
	//计算各二次风门du[3-5]
	if(3==(sd[3]+sd[4]+sd[5])){
		if(du2_tmp>0.0){//加二次风
			if(ao_top[4]>0 && ao_top[5]>0)du[3]=du2_tmp;//下二次风门全开，开总二次风门
			else{
				if(P2_state>0)     {du[4]=0.5*du2_tmp;du[5]=0.5*du2_tmp;}                    //压力高，开下二次风门
				else if(P2_state<0) du[3]=du2_tmp;                                           //压力低，开总二次风门
				else               {du[3]=0.5*du2_tmp;du[4]=0.25*du2_tmp;du[5]=0.25*du2_tmp;}//压力中，配合开3个二次风门
			}
		}
		else{           //减二次风
			if(ao_top[3]<0)        {du[4]=0.5*du2_tmp;du[5]=0.5*du2_tmp;}//总二次风门全关，关下二次风门
			else{
				if(P2_state>0)      du[3]=du2_tmp;                                           //压力高，关总二次风门
				else if(P2_state<0){du[4]=0.5*du2_tmp;du[5]=0.5*du2_tmp;}                    //压力低，关下二次风门
				else               {du[3]=0.5*du2_tmp;du[4]=0.25*du2_tmp;du[5]=0.25*du2_tmp;}//压力中，配合关3个二次风门
			}
		}
	}
	else du[3]=du2_tmp;

	//一次风机电流越限，强制拉回
	if(nfjdl1>=0 && auto_flag==sd[0]){
		if(aipoint[nfjdl1].av<ai_run_l[nfjdl1] && 0==cont_fjdl[0]){du[0]=max( 0.5,du[0]);	cont_fjdl[0]=-30;}
	    if(aipoint[nfjdl1].av>ai_run_h[nfjdl1] && 0==cont_fjdl[0]){du[0]=min(-0.5,du[0]);	cont_fjdl[0]= 30;}
	}
	
	//一次风量越限，强制拉回
	if(nycfl>=0 && auto_flag==sd[0]){
		if(aipoint[nycfl].av<ai_run_l[nycfl] && 0==cont_fjdl[0]){du[0]=max( 0.5,du[0]);	cont_fjdl[0]=-30;}
	    if(aipoint[nycfl].av>ai_run_h[nycfl] && 0==cont_fjdl[0]){du[0]=min(-0.5,du[0]);	cont_fjdl[0]= 30;}
	}

	//计算控制输出增量
	for(i=0;i<nao_num;i++){
		alfa[i]=xz[xz_xh].xz[15+i];//以一次总风门为基础，产生同样风量，其它各风门的相对加权系数
		if(sd[i]==auto_flag && 0==first_call_con_1){
			aa=max(50.0,xz[xz_xh].xz[21+i]);
		    if(aopoint[nao[i]].av>aa)alfa[i]=alfa[i]*aopoint[nao[i]].av/aa;//风门饱和非线性补偿
		    du[i]=alfa[i]*du[i];
			aopoint[nao[i]].av=aopoint[nao[i]].av+du[i];
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);

			if(zxq->zxqdd[nao[i]]){
				zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du[i];
			    if(aipoint[nfw[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao[i]]<-0.000001)zxq->fdao[nao[i]]=0.0;
			    if(aipoint[nfw[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao[i]]> 0.000001)zxq->fdao[nao[i]]=0.0;
			}

		    //AO保护
		    cont_ao_ks[i]=0;//阀门卡塞计时:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
	    	k=(short)min(61.0,fw_his_time)-1;
			aa=5.0; bb=1.5;
		    for(j=0;j<k;j++){
			   	if((ao_his[i][j]-fw_his[i][j])> aa && fabs(fw_his[i][j]-fw_his[i][k])<bb)cont_ao_ks[i]++; //开卡塞计时
				if((ao_his[i][j]-fw_his[i][j])<-aa && fabs(fw_his[i][j]-fw_his[i][k])<bb)cont_ao_ks[i]--; //关卡塞计时
		    }
			    
			if(k==cont_ao_ks[i] || -k==cont_ao_ks[i]){//阀门卡塞，切手动，AO跟踪阀位
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=25;
			    aopoint[nao[i]].av=aipoint[nfw[i]].av;
		    }
	        else if(fabs(aopoint[nao[i]].av-ao_his[i][0])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao[i]].av=ao_his[i][0];
			}
	        else if(fabs(aopoint[nao[i]].av-ao_his[i][1])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao[i]].av=ao_his[i][1];
			}
	        else if(fabs(aopoint[nao[i]].av-ao_his[i][2])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao[i]].av=ao_his[i][2];
			}
	        else if(fabs(aopoint[nao[i]].av-ao_his[i][3])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao[i]].av=ao_his[i][3];
			}
	        else if(fabs(aopoint[nao[i]].av-ao_his[i][4])>looppara[iloop].fDifferFw){//AO算错，切手动，AO保持上次输出值
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=26;
			    aopoint[nao[i]].av=ao_his[i][4];
			}
		}
		if(nma[i]>=0)MA[nma[i]]=sd[i];
	}

	j=(short)min(120,(fw_his_time-1));
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i])det_ao[i]=aopoint[nao[i]].av-ao_his[i][j];
	    else                det_ao[i]=0.0;
	 }

	//一次风门AO调节速度限制
	if((det_ao[0]>xz[xz_xh].xz[7] && du[0]>0.0001) || (det_ao[0]<-xz[xz_xh].xz[7] && du[0]<-0.0001))aopoint[nao[0]].av=ao_his[0][0];
	
	//送风对引风前馈补偿
	cc=0.0;
	for(i=0;i<nao_num;i++){
		if(nao[i]>=0){
			aa=aopoint[nao[i]].av*100.0/aipoint[nfw[i]].fLimitHigh;//ao归一化100
		    bb=max(60.0,xz[xz_xh].xz[21+i]);
		    if(aa<bb)dd=aa;                          //送风门AO线性区
		    else     dd=bb+(aa-bb)*bb/aa;            //送风门AO饱和非线性
		
		    dd=dd/max(0.1,xz[xz_xh].xz[15+i]);       //归一划到各自总风门
		    if(i>=3)dd=dd/max(0.1,xz[xz_xh].xz[14]); //归一划到一次总风门
		   	cc=cc+dd;
		}
	}
	j=ids[ids_xh].PointID[17];
	if(type_ai == ids[ids_xh].PointType[17] && j>=0 && j<ai_num){aipoint[j].av=cc; aipoint[j].nRet=0;}//送风门ao送引风回路作为前馈，AI虚点
	
	//送风系统负荷率计算
	sf_fh=100.0;
	if(auto_flag==sd[0])sf_fh=min(sf_fh,100.0*aopoint[nao[0]].av/max(0.1,ai_run_h[nfw[0]]));
	if(auto_flag==sd[3])sf_fh=min(sf_fh,100.0*aopoint[nao[3]].av/max(0.1,ai_run_h[nfw[3]]));
    sf_fh=min(100.0,sf_fh);
	if(sf_top_flag>0)sf_fh=100;
	if(O2_state<=-3)sf_fh=130;
	if(lcwd_state>=2)sf_fh=140;
	if(manu_flag==sf_loop_auto)sf_fh=50.0;
	
	j=ids[ids_xh].PointID[14]; //炉床温度变化率送OPU显示AI点
	if(type_ai==ids[ids_xh].PointType[14] && j>=0 && j<ai_num)    {aipoint[j].av=y0_his[0]-y0_his[60]; aipoint[j].nRet=0;}
 	
	j=ids[ids_xh].PointID[15]; //减温水负荷率送OPU显示AI点
	if(type_ai==ids[ids_xh].PointType[15] && j>=0 && j<ai_num)    {aipoint[j].av=jws_fh; aipoint[j].nRet=0;}
	
	j=ids[ids_xh].PointID[16];//送风负荷率送OPU显示AI点
	if(type_ai==ids[ids_xh].PointType[16] && j>=0 && j<ai_num)    {aipoint[j].av=sf_fh;  aipoint[j].nRet=0;}
	
	j=ids[ids_xh].PointID[18];//风温负荷率送协调站AO点
	if(type_ao==ids[ids_xh].PointType[18] && j>=0 && j<(ao_num-1)){aopoint[j].av=syj_fh; aipoint[j].nRet=0;}
	

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		ProcessValue[1][0]=e1;
		ProcessValue[1][1]=-de1;
		ProcessValue[1][2]=cont;
		ProcessValue[1][3]=cont1_zt;
		ProcessValue[1][4]=du[3];
		ProcessValue[1][5]=cfb_dm_flag;//du2_tmp;
		ProcessValue[1][6]=lsf_top_flag[1]+control_o2_fz;
		ProcessValue[1][7]=O2_state;
		ProcessValue[1][8]=cont_sfgz_gf1;
		ProcessValue[1][9]=ao_top[0];

		ProcessValue[0][0]=e0;
		ProcessValue[0][1]=-de0;
		ProcessValue[0][2]=display;
		ProcessValue[0][3]=cont0_zt;
		ProcessValue[0][4]=du[0];
		ProcessValue[0][5]=cont_sf12;//du1_tmp;
		ProcessValue[0][6]=lsf_top_flag[0]+control_cw_fz;
		ProcessValue[0][7]=lcwd_state;
		ProcessValue[0][8]=cont_sfgz_gf2;
		ProcessValue[0][9]=fb[0]+fb[1];
		
		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){ProcessValue[1][i]=0;	        ProcessValue[0][i]=0;    }
			for(i=0;i<6; i++){ProcessValue[1][i]=det_ao[i];	ProcessValue[0][i]=du[i];}
			ProcessValue[1][7]=xz[xz_xh].xz[7];
		}
		if(2==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=P2_state;
			ProcessValue[0][0]=P1_state;
			ProcessValue[1][1]=ai_run_h[ny0];
			ProcessValue[0][1]=ai_run_l[ny0];
			ProcessValue[1][2]=lcwd_mh;
			ProcessValue[0][2]=lcwd_ml;
			ProcessValue[0][3]=aipoint[ny0].av;
			ProcessValue[1][3]=sf_top_flag;
		}
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<6;i++){
				ProcessValue[1][i]=nao[i];
				ProcessValue[0][i]=sd[i];
			}
			ProcessValue[1][6]=fjdl_top[1];
			ProcessValue[0][6]=fjdl_top[0];
			ProcessValue[1][7]=cont_fjdl[1];
			ProcessValue[0][7]=cont_fjdl[0];
		}
		if(4==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][6]=control_o2_fz;
			ProcessValue[0][6]=control_cw_fz;
		}
   }
	
	for(i=0;i<nao_num;i++)sd_1[i]=sd[i];

	//阀位历史数据存储
	for(j=fw_his_time-1;j>0;j--){
		for(i=0;i<nao_num;i++){
			ao_his[i][j]=ao_his[i][j-1];
			fw_his[i][j]=fw_his[i][j-1];
		}
	}
	
	//存储历史数据
	for(j=o2_his_time-1;j>0;j--){
		y0_his[j]=y0_his[j-1];
		o2_his[j]=o2_his[j-1];
		p1_his[j]=p1_his[j-1];
		p2_his[j]=p2_his[j-1];
	}

	cont0_zt_1=cont0_zt;
	cont1_zt_1=cont1_zt;
	cont_sfgz_gf2_1=cont_sfgz_gf2;
	lcwd_state_1=lcwd_state;
	O2_state_1=O2_state;
	zd_num_1=zd_num;
	y0_run_h_1=ai_run_h[ny0];
	y0_run_l_1=ai_run_l[ny0];
	display_1=display;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];

}
