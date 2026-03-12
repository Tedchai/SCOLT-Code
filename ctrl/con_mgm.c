/******************************** con_mgm.c **********************************/
/* 控制原则：料位0—高—满，磨电流小—大—小，后半段制粉效率高，属于工作区；用n控制磨电流在后半区工作，当在前半区时（空磨），要快速拉到后半区。
   nao[0-9]：0磨入温、1磨入热、2磨入冷、3磨入再、4磨给煤、5排入乏气、6排入变频、7磨入混合
   MA：热风送粉0-3共用一个MA，乏气送粉0-2一个，3单设；nao[5-7]单设MA；
   启制粉或磨运行时，磨入口压力和出口温度由con_msf.c控制；磨煤机停止后，冷再全开，温热风全关，抽粉3分钟后，关再循环门，期间磨入口压力由排入口门控制。
   排入口门AO自动：启磨后逐渐由上限的50开70-80%，而后根据磨送风裕度调节，送风裕度长期低（<0)，开排入；长期高(>70&&冷风门开)，关排入。
   mod_xh:热风送粉：尽给煤回路设置，磨送风回路-1； 0-不      起停磨；  1—            启磨；2—            停磨。
          乏气送粉：磨送风、排粉机、给煤同。       0-不倒风（起停磨）；1—乏气倒温风，启磨；2—温风到乏气，停磨。
   optimal_area: =1,Kp<0，磨电流工作在右侧,优化区；=0，Kp>0，磨电流工作在左侧,非优化区。
*/
#include "proj.h"
void con_mgm(const short iloop,const short nao_num)
{
	static float e0_1[2],ud0_1[2],fb0_1[2][2],fb1_1[2][2],fcont_mmj_run[2];
	static float gmj_ao_his[2][zhfxt_his_time],fw4_h_1[2],sp0_1[2];
	static float cfyl_his[2][zhfxt_his_time],e_myl_1[2],ud_myl_1[2],gml_1[2];
	static short cont_mmj_run_1[2],cont_stop_gmj[2],cont_stop_pfj[2],cont_prkm[2],stop_pfj_1[2],cont_pdks[2];
	static short cont0[2],cont_y0_erro[2],cont1[2],cont_y1_erro[2],sd_1[2][10],cont_aoks[2][10],pfj_run_1[2],cont_wfm_ctrol[2];
	static short first_call_ctrl_delay[2],cont_open_zxhm[2],cont_open_zxhm_1[2],msf_loop_auto_1[2];
	static short cont_self_opt_1[2],cont_self_opt_delay[2],i_opu_limit_time[2];
	static short cont_mwd_low[2],cont_mwd_low_1[2],cont_cfyl_low[2],cont_cfyl_low_1[2],cont_wdyl_low[2],cont_sp0[2];
	static short mgm_loop_mod_1[2],msf_loop_mod_1[2],cont_gm_prwd[2],gyyb_run[2],cont_mmj_stop[2],do_mmj_1[2];
	float  aa,bb,e0,de0_fz,de0_pid,e1,de1_fz,du[10],fmsc[10],fb0,fb1,msf_yd,det_gmjao,det_mdl,det_mwd,mdl_max;
	float  ao4_initial_value,ao4_initial_value_rest,e_myl,du_pr;
	short  nsp0,ny0,ny1,pid_loop0,pid_loop1,pid_loop2,fz_loop0,fz_loop1;
	short  nao[10],nfw[10],nma[10],sd[10],ao_top[10],y0_aver_time,pid_test,Ti0,fz0_time,fz1_time,qm_data_time;
	short  i,j,k,l,kkk,jjj,xz_xh,mod_xh,ids_xh,zfxt_xh,imdl_max,lfj_run,bpq_run,stop_pfj,bp_to_gp,optimal_area;
	short  ndi_allow_stop_mmj1,ndi_allow_stop_mmj2,ndi_allow_stop_pfj,nai_stop_mmj,nsp_stop_mmj,nsp_optimal_area;
	short  ndo_gmj[2],ndo_mmj[2],ndo_pfj[2],ndo_lfj[2],ndo_bpq[2],ndo_gyyb[4],opt_result;
    short  scfm_num,scfm_state,hhfm_state,gmjckm_state,force_dec_time;
   
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	for(i=0;i<10;i++){nao[i]=-1;nfw[i]=-1;nma[i]=-1;sd[i]=0;ao_top[i]=0;du[i]=0.0;fmsc[i]=0.0;}
	
	//计算内、外环控制器、被控量AI点及其设定值等序号。
	pid_loop0=loop[iloop].npidloop[0];if(pid_loop0<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//调节给煤机转速磨煤机电流时间均值的控制器
	fz_loop0=loop[iloop].nfzloop[0];  if(fz_loop0<0) {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//调节给煤机转速寻找磨电流最优值的控制器  
	fz_loop1=loop[iloop].nfzloop[1];  if(fz_loop1<0) {loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//调节给煤机转速控制粗分压力的控制器  
	
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)    {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//内环被控量AI点序号，磨电流时间均值
	ny1=loop[iloop].ny1;              if(ny1<0   || ny1>=ai_num)    {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset;if(nsp0<0  || nsp0>=sp_num)   {loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//内环设定值数组序号
	mod_xh=loop[iloop].nModxh;       if(mod_xh<0 || mod_xh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式
	xz_xh=loop[iloop].nxz;           if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;        if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号
	zfxt_xh=(short)xz[xz_xh].xz[0];      if(zfxt_xh<0 || zfxt_xh>1){loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;}//磨煤机序号错

	if(0==con_msf_call[zfxt_xh]){loop[iloop].wCutWarn=2000;loop_call[iloop]=0;return;}//磨送风回路不调用，报警，退出

	//来自con_msf.c的AO点
	for(i=0;i<10;i++)nao[i]=nao_zfxt[zfxt_xh][i]; //来自con_msf.c的AO点：磨入温0、磨入热1、磨入冷2、磨入再3、磨入混7
	nao[4]=loop[iloop].nao; if(nao[4]<0 || nao[4]>=ao_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//给煤ao
	
	if(0==con_sf_call)zhifxt_type=(short)xz[xz_xh].xz[15]; if(zhifxt_type<0 || zhifxt_type>1)loop[iloop].wCutWarn=15;//0—乏气送粉；1—热风送粉;
		
	//热风送粉：排粉机参与磨启停控制，调节排入门开度控制系统负压、磨入口压力、磨送风裕度
	if(zhifxt_type>0){
		pid_loop1=loop[iloop].npidloop[1];if(pid_loop1<0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//调节排粉机入口门开度控制粗分压力的控制器
    
	    //设置排入口乏气门
		nao[5]=ids[ids_xh].PointID[4]; if(type_ao!=ids[ids_xh].PointType[4] || nao[5]<0 || nao[5]>=ao_num){loop[iloop].wCutWarn=104;loop_call[iloop]=0;return;}//排入乏气门AO
	    prkmao_his[zfxt_xh][0]=aopoint[nao[5]].av;
	    j=ids[ids_xh].PointID[16]; if(type_ao==ids[ids_xh].PointType[16] && j>=0 && j<ao_num)nao[6]=j;//排入口变频AO
	}

	mgm_loop_mod[zfxt_xh]=MOD[mod_xh];          //控制模式数组序号，1-启动,2-停止，
    if(first_call_con_1)mgm_loop_mod[zfxt_xh]=0;//程序初始化期间不允许一键启停操作

	j=ids[ids_xh].PointID[11];//磨抽粉时间到停磨允许DI点
	if(type_di==ids[ids_xh].PointType[11] && j>=0 && j<di_num){ndi_allow_stop_mmj1=j;  dipoint[j].nRet=0;}
	else                                                       ndi_allow_stop_mmj1=-1;
	j=ids[ids_xh].PointID[12];//磨电流拉平后停磨允许DI点
	if(type_di==ids[ids_xh].PointType[12] && j>=0 && j<di_num){ndi_allow_stop_mmj2=j;  dipoint[j].nRet=0;}
	else                                                       ndi_allow_stop_mmj2=-1;
	j=ids[ids_xh].PointID[13];//停排允许DI点
	if(type_di==ids[ids_xh].PointType[13] && j>=0 && j<di_num){ndi_allow_stop_pfj=j;  dipoint[j].nRet=0;}
	else                                                       ndi_allow_stop_pfj=-1;
	nai_stop_mmj=ids[ids_xh].PointID[14];if(type_ai!=ids[ids_xh].PointType[14] || nai_stop_mmj<0 || nai_stop_mmj>=ai_num){loop[iloop].wCutWarn=114; loop_call[iloop]=0;return;}//停磨计数
	aipoint[nai_stop_mmj].nRet=0;
	nsp_stop_mmj=aipoint[nai_stop_mmj].nSPPacketOffset;if(nsp_stop_mmj<0       || nsp_stop_mmj>=sp_num)                  {loop[iloop].wCutWarn=1141;loop_call[iloop]=0;return;}//停磨允许标志
			
	//计算磨煤机控制工作区：借用磨送风裕度AI点引入磨电流工作区设定SP序号，SP值：1——右侧，优化区；0——左侧，非优区；
	j=ids[ids_xh].PointID[18];       if(type_ai!=ids[ids_xh].PointType[18] || j<0 || j>(ai_num-2)){loop[iloop].wCutWarn=118;loop_call[iloop]=0;return;}//磨送风裕度AI点
	nsp_optimal_area=aipoint[j].nSPPacketOffset;if(nsp_optimal_area<0 || nsp_optimal_area>=sp_num){loop[iloop].wCutWarn=1181;loop_call[iloop]=0;return;}
	optimal_area=(short)SP[nsp_optimal_area];
	if(optimal_area>1)optimal_area=1;
	if(optimal_area<0)optimal_area=0;

    aa=zhfxt_his_time/3.0;
    xz[xz_xh].xz[1]=min(xz[xz_xh].xz[1],aa);
	fzloop[fz_loop0].fzst[8]=min(fzloop[fz_loop0].fzst[8],aa);

	y0_aver_time=(short)xz[xz_xh].xz[1];//y0平均值时间
	if(2==mgm_loop_mod[zfxt_xh])y0_aver_time=(short)min(90,y0_aver_time);//停磨期间减小平均值时间，以缩短停磨电流拉平判断时间，2019-11-18
	Ti0=(short)pidloop[pid_loop0].pid[1];
	if(Ti0>9999.0){pid_test=1;Ti0=1000;}
	qm_data_time=(short)max(120,(y0_aver_time+10));

	fz0_time=(short)max(y0_aver_time,fzloop[fz_loop0].fzst[8]);fz0_time=(short)min(fz0_time,0.5*zhfxt_his_time);
	fz1_time=(short)fzloop[fz_loop1].fzst[8];//给煤机AO控制粗分压力的周期
    force_dec_time=fz1_time;

    if(mgm_loop_mod_1[zfxt_xh]!=mgm_loop_mod[zfxt_xh])cont_prkm[zfxt_xh]=0;
	for(i=0;i<10;i++){
		ao_top[i]=0;
		if(nao[i]>=0){
			nfw[i]=aopoint[nao[i]].nAIID;          if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AI点序号
		    nma[i]=aopoint[nao[i]].nMAPacketOffset;if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
			if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		    sd[i]=MA[nma[i]];
			
			if(mgm_loop_mod[zfxt_xh]>0 && 0==mgm_loop_mod_1[zfxt_xh])sd[i]=auto_flag;//启停制粉瞬间，AO投自动
			
			if(auto_flag==sd[i] && AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;//自动状态下，脉冲执行器点动
	        if(auto_flag==sd[5])                                       zxq->zxqdd[nao[5]]=0;//排入口门自动调节期间非点动
			
			if(mgm_loop_mod[zfxt_xh]>0)zxq->zxqdd[nao[i]]=0;//启停制粉过程中，AO非点动
			
			aa=aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow;
		    if(zxq->zxqdd[nao[i]]){aopoint[nao[i]].av=aipoint[nfw[i]].av;fmsc[i]=0.030*aa;}//执行器点动，  AO跟踪阀位
		    else                  {zxq->fdao[nao[i]]=0.0;                fmsc[i]=0.001*aa;}//执行器非点动，脉冲输出清零 
		    ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+5*fmsc[i]));

			//计算AO到限标志：-1下限；1上限；
		    if(aopoint[nao[i]].av<(max(aopoint[nao[i]].fLimitLow, ai_run_l[nfw[i]])+fmsc[i]))ao_top[i]=-1;//下限
		    if(aopoint[nao[i]].av>(min(aopoint[nao[i]].fLimitHigh,ai_run_h[nfw[i]])-fmsc[i]))ao_top[i]= 1;//上限

			//计算ao卡塞
			if(     (aopoint[nao[i]].av-aipoint[nfw[i]].av)> (0.15*aa))cont_aoks[zfxt_xh][i]++;//ao卡塞计时
			else if((aopoint[nao[i]].av-aipoint[nfw[i]].av)<-(0.15*aa))cont_aoks[zfxt_xh][i]--;//ao卡塞计时
		    else cont_aoks[zfxt_xh][i]=0;
			if(cont_aoks[zfxt_xh][i]> 1000)cont_aoks[zfxt_xh][i]= 1000;
			if(cont_aoks[zfxt_xh][i]<-1000)cont_aoks[zfxt_xh][i]=-1000;

			//风门卡塞，退出一键启停
			if(fabs(cont_aoks[zfxt_xh][i])>60 && i!=4 && i!=0 && mgm_loop_mod[zfxt_xh]>0){
				mgm_loop_mod[zfxt_xh]=0;
				loop[iloop].wCutWarn=41;
			}
		}
	}
	
	//排粉机入口乏气门运行上下限设置，2019-10-21
	if(nao[5]>=0){
        if(auto_flag==sd[5])zxq->zxqdd[nao[5]]=0;//排入口门自动调节期间非点动
		if(aipoint[nfw[5]].fRunLow<5 ){loop[iloop].wCutWarn=1041;loop_call[iloop]=0;return;}//排入乏气门未设运行下限
		if(aipoint[nfw[5]].fRunHigh<5){loop[iloop].wCutWarn=1042;loop_call[iloop]=0;return;}//排入乏气门未设运行上限
	}

	//利用磨送风回路计算的top
	ao_top[0]=wfm_top[zfxt_xh];//磨入温风门
    ao_top[1]=rfm_top[zfxt_xh];//磨入热风门
    ao_top[2]=lfm_top[zfxt_xh];//磨入冷风门
    ao_top[3]=zxhm_top[zfxt_xh];//磨入再循环风门
    ao_top[7]=mrhhm_top[zfxt_xh];//磨入混合门

	if(cont_aoks[zfxt_xh][3]>60)ai_run_h[nfw[3]]=aipoint[nfw[3]].av-1.0;//再循环门卡塞，降低运行上限

	if(0==loop_call_1[iloop])sd[4]=manu_flag;//本控制回路初次调用，切手动并初始化

	for(i=0;i<2;i++){
		ndo_pfj[i]=-1; ndo_lfj[i]=-1; ndo_bpq[i]=-1;            
		if(zhifxt_type>0){//热风送粉，排粉机参与磨启停控制
			if(nao[6]>=0){//排粉机变频器
				ndo_lfj[i]=ids[ids_xh].PointID[0]+i;if(type_do!=ids[ids_xh].PointType[0] || ndo_lfj[0]<0 || ndo_lfj[i]>=do_num){loop[iloop].wCutWarn=100;loop_call[iloop]=0;return;}//冷风机DO
				ndo_bpq[i]=ids[ids_xh].PointID[1]+i;if(type_do!=ids[ids_xh].PointType[1] || ndo_bpq[0]<0 || ndo_bpq[i]>=do_num){loop[iloop].wCutWarn=101;loop_call[iloop]=0;return;}//变频器DO
			}
			ndo_pfj[i]=ids[ids_xh].PointID[5]+i;    if(type_do!=ids[ids_xh].PointType[5] || ndo_pfj[0]<0 || ndo_pfj[i]>=do_num){loop[iloop].wCutWarn=105;loop_call[iloop]=0;return;}//排粉机启停DO点错
		}
		ndo_mmj[i]=ids[ids_xh].PointID[6]+i;        if(type_do!=ids[ids_xh].PointType[6] || ndo_mmj[0]<0 || ndo_mmj[i]>=do_num){loop[iloop].wCutWarn=106;loop_call[iloop]=0;return;}//磨煤机启停DO点错
		ndo_gmj[i]=ids[ids_xh].PointID[7]+i;        if(type_do!=ids[ids_xh].PointType[7] || ndo_gmj[0]<0 || ndo_gmj[i]>=do_num){loop[iloop].wCutWarn=107;loop_call[iloop]=0;return;}//给煤机启停DO点错
	}
	
	//高压油泵DO：#1启、#1停、#2启、#2停
	for(i=0;i<4;i++)ndo_gyyb[i]=-1;
	j=ids[ids_xh].PointID[3];
	if(type_do==ids[ids_xh].PointType[3] && j>=0 && (j+3)<do_num){
		for(i=0;i<4;i++)ndo_gyyb[i]=j+i;
		l=0;j=0;
		for(i=0;i<2;i++){
			k=dopoint[ndo_gyyb[2*i]].nDIID;
			if(k>=0 && k<di_num){l=l+dipoint[k].dv;j++;}
		}
		if(l>0)gyyb_run[zfxt_xh]++;
		else   gyyb_run[zfxt_xh]=0;
		if(0==j)loop[iloop].wCutWarn=1031;//高压油泵DO点无阀位返回点

    	if(gyyb_run[zfxt_xh]>0 && 0==cont_mmj_run[zfxt_xh])cont_mmj_stop[zfxt_xh]--;
	    else                                               cont_mmj_stop[zfxt_xh]=0;
	    if(cont_mmj_stop[zfxt_xh]<-3600)                   cont_mmj_stop[zfxt_xh]=-3600;
        
		//启磨3分钟后，停高压油泵；	
		if(gyyb_run[zfxt_xh]>210 && cont_mmj_run[zfxt_xh]>180 && cont_mmj_run[zfxt_xh]<360 && mgm_loop_mod[zfxt_xh]!=2){
			for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],0); SetDO(ndo_gyyb[2*i+1],1);}
		}
        
		//停磨1分钟后，停高压油泵	
		if(gyyb_run[zfxt_xh]>90 && cont_mmj_stop[zfxt_xh]<-60 && gmj_dmi[zfxt_xh]<0 && mgm_loop_mod[zfxt_xh]!=1){
			for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],0); SetDO(ndo_gyyb[2*i+1],1);}
		}
	}
	else{gyyb_run[zfxt_xh]=3600;cont_mmj_stop[zfxt_xh]=0;}
	if(gyyb_run[zfxt_xh]>3600)gyyb_run[zfxt_xh]=3600;
   
	//计算给煤机运行：
	j=dopoint[ndo_gmj[0]].nDIID;
	if(j>=0 && j<di_num){
		if(1==dipoint[j].dv)cont_gmj_run[zfxt_xh]++;
		else                cont_gmj_run[zfxt_xh]=0;
	}
	else if(nai_gmjdl[zfxt_xh]>=0){
		if(aipoint[nai_gmjdl[zfxt_xh]].av>aipoint[nai_gmjdl[zfxt_xh]].fRunLow)cont_gmj_run[zfxt_xh]++;
		else                                                                  cont_gmj_run[zfxt_xh]=0;
	}
	if(cont_gmj_run[zfxt_xh]>9999)cont_gmj_run[zfxt_xh]=9999;
	
    //计算排粉机运行状态
	pfj_run[zfxt_xh]=-1;
	if(0==zhifxt_type)pfj_run[zfxt_xh]=1;//乏气送粉，排粉机始终运行,不参与磨启停控制
	else{                                //热风送粉，排粉机参与磨启停控制
		j=dopoint[ndo_pfj[0]].nDIID;if(j<0 || j>=di_num){loop[iloop].wCutWarn=109;loop_call[iloop]=0;return;}
		pfj_run[zfxt_xh]=dipoint[j].dv;
	}
	if(1==pfj_run_1[zfxt_xh] && 0==pfj_run[zfxt_xh] && 1==mgm_loop_mod[zfxt_xh])mgm_loop_mod[zfxt_xh]=0;//排粉机停止，终止启磨过程

	if(ndo_lfj[0]>=0 && ndo_lfj[1]>=0){
		j=dopoint[ndo_lfj[0]].nDIID;if(j<0 || j>=di_num){loop[iloop].wCutWarn=100;loop_call[iloop]=0;return;}
		lfj_run=dipoint[j].dv;
	}
	else lfj_run=1;

	
	bpq_run=-1;
	if(ndo_bpq[0]>=0 && ndo_bpq[1]>=0){
		j=dopoint[ndo_bpq[0]].nDIID;if(j<0 || j>=di_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}
	    bpq_run=dipoint[j].dv;
	}
	
	//变频转工频状态
	if(nao[6]>=0){
		pid_loop2=loop[iloop].npidloop[2];                                  if(pid_loop2<0){loop[iloop].wCutWarn=1999;loop_call[iloop]=0;return;}//排粉机变频器控制器，控制磨入口压力
		j=ids[ids_xh].PointID[2]; if(type_di!=ids[ids_xh].PointType[2] || j<0 || j>=di_num){loop[iloop].wCutWarn=102; loop_call[iloop]=0;return;}//排粉机工频状态
		if(     1==bpq_run && 0==dipoint[j].dv)bp_to_gp=0;
		else if(0==bpq_run && 1==dipoint[j].dv)bp_to_gp=1;
		else                                   bp_to_gp=-1;
	}
	else                                       bp_to_gp=1;
	

	//计算内环输出补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(aipoint[j].nRet!=0)fb0_1[zfxt_xh][i]=aipoint[j].av;
			aa=aipoint[j].av-fb0_1[zfxt_xh][i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.02 && 0==aipoint[j].nRet)fb0=fb0+aa*looppara[iloop].fb0[i];
		    fb0_1[zfxt_xh][i]=aipoint[j].av;
	    }
	    else fb0_1[zfxt_xh][i]=0.0;
	}
	//计算外环输出补偿
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(aipoint[j].nRet!=0)fb1_1[zfxt_xh][i]=aipoint[j].av;
			aa=aipoint[j].av-fb1_1[zfxt_xh][i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.5 && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
		    fb1_1[zfxt_xh][i]=aipoint[j].av;
	   }
	   else fb1_1[zfxt_xh][i]=0.0;
	}

	if(cont0[zfxt_xh]>0)    cont0[zfxt_xh]--;
	if(cont0[zfxt_xh]<0)    cont0[zfxt_xh]++;
	if(cont1[zfxt_xh]>0)    cont1[zfxt_xh]--;
	if(cont1[zfxt_xh]<0)    cont1[zfxt_xh]++;
	if(cont_stop_pfj[zfxt_xh]>0)cont_stop_pfj[zfxt_xh]--;
	if(cont_stop_pfj[zfxt_xh]<0)cont_stop_pfj[zfxt_xh]++;
    if(cont_self_opt[zfxt_xh]>0)cont_self_opt[zfxt_xh]--;
    if(cont_self_opt[zfxt_xh]<0)cont_self_opt[zfxt_xh]++;
	if(first_call_ctrl_delay[zfxt_xh]>0)first_call_ctrl_delay[zfxt_xh]--;
	if(first_call_ctrl_delay[zfxt_xh]<0)first_call_ctrl_delay[zfxt_xh]++;
	if(cont_self_opt_delay[zfxt_xh]>0)cont_self_opt_delay[zfxt_xh]--;
	if(cont_self_opt_delay[zfxt_xh]<0)cont_self_opt_delay[zfxt_xh]++;
    if(cont_prkm[zfxt_xh]>0)cont_prkm[zfxt_xh]--;
    if(cont_prkm[zfxt_xh]<0)cont_prkm[zfxt_xh]++;
    if(i_opu_limit_time[zfxt_xh]>0)i_opu_limit_time[zfxt_xh]--;
    if(i_opu_limit_time[zfxt_xh]<0)i_opu_limit_time[zfxt_xh]++;
    if(cont_close_rfm_when_stop[zfxt_xh]>0)cont_close_rfm_when_stop[zfxt_xh]--;
    if(cont_close_rfm_when_stop[zfxt_xh]<0)cont_close_rfm_when_stop[zfxt_xh]++;
    if(cont_wfm_ctrol[zfxt_xh]>0)cont_wfm_ctrol[zfxt_xh]--;
    if(cont_wfm_ctrol[zfxt_xh]<0)cont_wfm_ctrol[zfxt_xh]++;
	if(cont_gm_prwd[zfxt_xh]>0)cont_gm_prwd[zfxt_xh]--;
	if(cont_gm_prwd[zfxt_xh]<0)cont_gm_prwd[zfxt_xh]++;
    if(cont_sp0[zfxt_xh]>0)cont_sp0[zfxt_xh]--;
    if(cont_sp0[zfxt_xh]<0)cont_sp0[zfxt_xh]++;
	if(cont_pdks[zfxt_xh]>0)cont_pdks[zfxt_xh]--;
	if(cont_pdks[zfxt_xh]<0)cont_pdks[zfxt_xh]++;
	if(cont_open_zxhm[zfxt_xh]>0)cont_open_zxhm[zfxt_xh]--;//停排后如果磨温度高，再循环门开600秒
	if(cont_open_zxhm[zfxt_xh]<0)cont_open_zxhm[zfxt_xh]++;

	//统计被控信号的故障次数
	if(aipoint[ny0].nRet!=0)cont_y0_erro[zfxt_xh]++;
	else                    cont_y0_erro[zfxt_xh]=0;
	if(cont_y0_erro[zfxt_xh]>100)cont_y0_erro[zfxt_xh]=100;
	
	if(aipoint[ny1].nRet!=0)cont_y1_erro[zfxt_xh]++;
	else                    cont_y1_erro[zfxt_xh]=0;
	if(cont_y1_erro[zfxt_xh]>100)cont_y1_erro[zfxt_xh]=100;
	
	e_myl=sp_myl[zfxt_xh]-myl_his[zfxt_xh][0];//磨入口压力偏差，一键停给煤机后，由排入口门控制

	
	//计算送风裕度=温再冷风门裕度+温度修正
	det_mwd=mwd_his[zfxt_xh][0]-mwd_his[zfxt_xh][30];
	if(cont_mmj_run[zfxt_xh]>0 && cont_mmj_run[zfxt_xh]<zhfxt_start_time)aa=min(mwd_cut_l[zfxt_xh],mwd_l[zfxt_xh]);//一键启磨初期，放宽msf_yd计算
	else                                                                 aa=mwd_l[zfxt_xh];
	msf_yd=0.3*lf_yd[zfxt_xh]+(mwd_his[zfxt_xh][0]-aa)*xz[xz_xh].xz[10]+det_mwd*xz[xz_xh].xz[11];//温度修正
	
	e0=SP[nsp0]-aipoint[ny0].av;
	de0_pid=e0-e0_1[zfxt_xh];
	de0_fz=mdl_aver_his[zfxt_xh][y0_aver_time]-mdl_aver_his[zfxt_xh][0];
	
	e1=ai_run_l[ny1]-aipoint[ny1].av;
	de1_fz=cfyl_his[zfxt_xh][5]-cfyl_his[zfxt_xh][0];

	if(     aipoint[ny1].av>(ai_run_l[ny1]+4.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=4;
	else if(aipoint[ny1].av>(ai_run_l[ny1]+3.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=3;
	else if(aipoint[ny1].av>(ai_run_l[ny1]+2.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=2;
	else if(aipoint[ny1].av>(ai_run_l[ny1]+1.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=1;
	else if(aipoint[ny1].av> ai_run_l[ny1]                              )cfyl_state[zfxt_xh]=0;
	else if(aipoint[ny1].av>(ai_run_l[ny1]-2.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=-1;
	else if(aipoint[ny1].av>(ai_run_l[ny1]-3.0*fzloop[fz_loop1].fzst[4]))cfyl_state[zfxt_xh]=-2;
	else                                                                 cfyl_state[zfxt_xh]=-3;

    //程序启动初始化
	if(first_call_con_1  || 0==loop_call_1[iloop]){//数据初始化，first_call_con_1使得con_msf为本回路提供初始值
		e0_1[zfxt_xh]=e0;
		ud0_1[zfxt_xh]=0.0;
		cont0[zfxt_xh]=y0_aver_time+5;
		cont1[zfxt_xh]=y0_aver_time+5;
		first_call_ctrl_delay[zfxt_xh]=y0_aver_time+10;
		
		e_myl_1[zfxt_xh]=e_myl;
		ud_myl_1[zfxt_xh]=0.0;
		
		aipoint[ny0].av=mdl_his[zfxt_xh][0];
		for(i=0;i<zhfxt_his_time;i++){
			mdl_aver_his[zfxt_xh][i]=mdl_his[zfxt_xh][0];
		    gmj_ao_his[zfxt_xh][i]=aopoint[nao[4]].av;
			cfyl_his[zfxt_xh][i]=aipoint[ny1].av;//粗分压力
	    }
		
		cont_y0_erro[zfxt_xh]=0;
		cont_y1_erro[zfxt_xh]=0;
		mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
		cont_stop_gmj[zfxt_xh]=0;
		cont_stop_pfj[zfxt_xh]=0;
		cont_self_opt[zfxt_xh]=0;
		cont_self_opt_1[zfxt_xh]=0;
		cont_self_opt_delay[zfxt_xh]=1.5*y0_aver_time;
		
		if(cont_mmj_run[zfxt_xh]>0){cont_mmj_run[zfxt_xh]=32000;	fcont_mmj_run[zfxt_xh]=1.0;}
		else                       {cont_mmj_run[zfxt_xh]=0;		fcont_mmj_run[zfxt_xh]=0.0;}
		cont_mmj_run_1[zfxt_xh]=cont_mmj_run[zfxt_xh];
	    
		if(cont_gmj_run[zfxt_xh]>0)cont_gmj_run[zfxt_xh]=1700;

		cont_prkm[zfxt_xh]=0;
		i_opu_limit_time[zfxt_xh]=0;
		stop_pfj_1[zfxt_xh]=0;
		j=ids[ids_xh].PointID[17];
		if(type_ai==ids[ids_xh].PointType[17] && j>=0 && j<ai_num){aipoint[j].av=0.0;aipoint[j].nRet=0;}
		for(i=0;i<10;i++)cont_aoks[zfxt_xh][i]=0;
		pfj_run_1[zfxt_xh]=pfj_run[zfxt_xh];
		cont_wfm_ctrol[zfxt_xh]=0;
		cont_mwd_low[zfxt_xh]=0;
		cont_mwd_low_1[zfxt_xh]=0;
		cont_cfyl_low[zfxt_xh]=0;
		cont_cfyl_low_1[zfxt_xh]=0;
		cont_wdyl_low[zfxt_xh]=0;
        msf_loop_mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
		cont_gm_prwd[zfxt_xh]=0;
		cont_mmj_stop[zfxt_xh]=0;
		gml_1[zfxt_xh]=0.0;
		do_mmj_1[zfxt_xh]=dopoint[ndo_mmj[0]].dv;
		cont_pdks[zfxt_xh]=0;
		cont_open_zxhm[zfxt_xh]=0;
		fw4_h_1[zfxt_xh]=ai_run_h[nfw[4]];
		sp0_1[zfxt_xh]=SP[nsp0];
		cont_sp0[zfxt_xh]=y0_aver_time+10;
		msf_loop_auto_1[zfxt_xh]=msf_loop_auto[zfxt_xh];
		return;
	}

	//磨送风、磨给煤切手动，一键启停模式退出
    if(1==msf_loop_auto_1[zfxt_xh]     && 0==msf_loop_auto[zfxt_xh])mgm_loop_mod[zfxt_xh]=0;
    if(1==sd_1[zfxt_xh][4] && 0==sd[4] && 1==mgm_loop_mod[zfxt_xh] )mgm_loop_mod[zfxt_xh]=0;

	if(2==(short)xz[xz_xh].xz[13]){
		SP[nsp0]=sp0_1[zfxt_xh];
	    if(auto_flag==sd[4])aopoint[nao[4]].av=gmj_ao_his[zfxt_xh][0];
    }
	if(1==(short)xz[xz_xh].xz[13] && auto_flag==sd[4]){
		SP[nsp0]=sp0_1[zfxt_xh];
	    aopoint[nao[4]].av=gmj_ao_his[zfxt_xh][0];
	}
	//磨送风裕度低或粗分压力低，司炉不可加煤
	if(auto_flag==sd[4] && (msf_yd<xz[xz_xh].xz[9] || e1>-fzloop[fz_loop1].fzst[4])){
		if(0==optimal_area)SP[nsp0]=min(SP[nsp0],sp0_1[zfxt_xh]);//非优区，不可增加磨电流给定值
		else               SP[nsp0]=max(SP[nsp0],sp0_1[zfxt_xh]);//优化区，不可减少磨电流给定值
	}
   
	//人为终止一键启停，所有回路切手动，2019-06-13
	if(mgm_loop_mod_1[zfxt_xh]>0 && 0==mgm_loop_mod[zfxt_xh]) for(i=0;i<10;i++){sd[i]=manu_flag;loop[iloop].wCutWarn=2001;}
	
	//排入口门调节，粗分压力变化=0
	aa=0.0;bb=1000.0;
	for(i=0;i<300;i++){
		aa=max(aa,prkmao_his[zfxt_xh][i]);
		bb=min(bb,prkmao_his[zfxt_xh][i]);
	}
	if((aa-bb)>0.1)de1_fz=0.0;


	if(cont_mmj_run[zfxt_xh]>0)      fcont_mmj_run[zfxt_xh]=fcont_mmj_run[zfxt_xh]+0.0002778;
	else                             fcont_mmj_run[zfxt_xh]=0.0;
	if(fcont_mmj_run[zfxt_xh]>9999.0)fcont_mmj_run[zfxt_xh]=9999.0;

	//给煤机断煤判断
	if(nai_gml[zfxt_xh]>=0){
		aa=ai_run_l[nai_gml[zfxt_xh]];
		if(cont_gmj_run[zfxt_xh]>0 && aopoint[nao[4]].av>(0.1*ai_run_h[nfw[4]]) && 
			gml_1[zfxt_xh]>aa && aipoint[nai_gml[zfxt_xh]].av<aa && 0==mgm_loop_mod[zfxt_xh])loop[iloop].wCutWarn=50;
		gml_1[zfxt_xh]=aipoint[nai_gml[zfxt_xh]].av;
	}
	else gml_1[zfxt_xh]=0.0;

	if(cont_mmj_run[zfxt_xh]>0)wfdfq_over[zfxt_xh]=0;

	//自寻优n初始值
	ao4_initial_value=0.75*ai_run_h[nfw[4]];
    ao4_initial_value_rest=0.20*ai_run_h[nfw[4]];
	
	//磨温度低计时：磨运行、温度低、热风没有调节余量
	if(cont_mmj_run[zfxt_xh]>(5*qm_data_time) && msf_yd<0.0 && (myl_state[zfxt_xh]>-3 || aopoint[nao[1]].av>(0.9*aipoint[nfw[1]].fRunHigh))){
		cont_mwd_low[zfxt_xh]++;
		if(mwd_state[zfxt_xh]<=-2 && lf_yd[zfxt_xh]<5.0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+2;
		if(mwd_state[zfxt_xh]<=-3 && lf_yd[zfxt_xh]<5.0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+3;
		if(mwd_state[zfxt_xh]<=-4 && lf_yd[zfxt_xh]<5.0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+4;
		if(mwd_state[zfxt_xh]<=-5 && lf_yd[zfxt_xh]<5.0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+5;
		if(mwd_state[zfxt_xh]<=-6 && lf_yd[zfxt_xh]<5.0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+6;
		aa=max(0.0,-det_mwd);
		k=(short)aa/0.1; if(k>10)k=10;
		if(k>0)cont_mwd_low[zfxt_xh]=cont_mwd_low[zfxt_xh]+k;
	}
	else cont_mwd_low[zfxt_xh]=0;
	if(mwd_state[zfxt_xh]>=0 || cont_mmj_run[zfxt_xh]<zhfxt_start_time)cont_mwd_low[zfxt_xh]=0;//躲过冷态一键启磨时磨温度上限临时提高
	cont_mwd_low[zfxt_xh]=(short)min(cont_mwd_low[zfxt_xh],(zhfxt_his_time-1));
	if(mgm_loop_mod[zfxt_xh]>0){cont_mwd_low[zfxt_xh]=0;cont_mwd_low_1[zfxt_xh]=0;}

	//粗分压力低计时：磨运行、非启停过程，计时到，减煤
	if(e1>-fzloop[fz_loop1].fzst[4] && cont_mmj_run[zfxt_xh]>zhfxt_start_time){
		cont_cfyl_low[zfxt_xh]++;
		if(e1>-fzloop[fz_loop1].fzst[3] && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+1;
		if(e1>-fzloop[fz_loop1].fzst[2] && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+2;
		if(e1>-fzloop[fz_loop1].fzst[1] && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+3;
		if(e1>-fzloop[fz_loop1].fzst[0] && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+4;
		if(e1>0                         && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+5;
		if(e1>fzloop[fz_loop1].fzst[1]  && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+6;
		if(e1>fzloop[fz_loop1].fzst[2]  && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+7;
		if(e1>fzloop[fz_loop1].fzst[3]  && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+8;
		if(e1>fzloop[fz_loop1].fzst[4]  && myl_state[zfxt_xh]>-4)cont_cfyl_low[zfxt_xh]=cont_cfyl_low[zfxt_xh]+9;
	}
	else cont_cfyl_low[zfxt_xh]=0;
	if(cont_mmj_run[zfxt_xh]<zhfxt_start_time)cont_cfyl_low[zfxt_xh]=0;//躲过冷态一键启磨时磨温度上限临时提高
	cont_cfyl_low[zfxt_xh]=(short)min(cont_cfyl_low[zfxt_xh],(zhfxt_his_time-1));
	if(mgm_loop_mod[zfxt_xh]>0){cont_cfyl_low[zfxt_xh]=0;cont_cfyl_low_1[zfxt_xh]=0;}

	//手动操作进入自寻优，SP代表“手动寻优”是否启动，opu操作下“5”,启动寻优。ai数值>0，显示“正在寻优”；=0，显示“优化区”；=-1，显示“非优区”。
	j=ids[ids_xh].PointID[19];   if(type_ai!=ids[ids_xh].PointType[19] || j<0 || j>(ai_num-2)){loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}
	k=aipoint[j].nSPPacketOffset;if(k<0 || k>=sp_num)                                         {loop[iloop].wCutWarn=1191;loop_call[iloop]=0;return;}
	if(0==optimal_area)SP[k]=0.0;//非优区，不启动寻优，2019-10-29川维
	if(SP[k]>1.2 && auto_flag==sd[4] && 0==cont_self_opt_delay[zfxt_xh] && 0==cont_self_opt[zfxt_xh] && cont_gmj_run[zfxt_xh]>0){
		i_opu_limit_time[zfxt_xh]=fz0_time;
		cont_self_opt[zfxt_xh]=zhfxt_his_time;
		cont_self_opt_delay[zfxt_xh]=0;
		cont0[zfxt_xh]=fz0_time;
		aopoint[nao[4]].av=max(aopoint[nao[4]].av,ao4_initial_value);
	}
	if(SP[k]> 1.0)SP[k]=SP[k]-1.0;
	if(SP[k]<-1.0)SP[k]=SP[k]+1.0;

    //优化区控制，工作点在“左侧”判断：磨温度>上限、粗分压力安全、AO减小、电流下降、冷风裕度大。进入自寻优
	k=(short)min(xz[xz_xh].xz[2],(zhfxt_his_time-1));         //数据时间
	det_gmjao=gmj_ao_his[zfxt_xh][0]-gmj_ao_his[zfxt_xh][k];  //给煤AO变化
	det_mdl=mdl_aver_his[zfxt_xh][0]-mdl_aver_his[zfxt_xh][k];//电流变化
	if(auto_flag==sd[4] && 1==optimal_area && 0==cont_self_opt[zfxt_xh] && cont_gmj_run[zfxt_xh]>(3*y0_aver_time) && 
		mwd_state[zfxt_xh]>0 && e1<-fzloop[fz_loop1].fzst[4] && 
		det_gmjao<xz[xz_xh].xz[3] && det_mdl<xz[xz_xh].xz[4] && lf_yd[zfxt_xh]>xz[xz_xh].xz[5]){
		i_opu_limit_time[zfxt_xh]=fz0_time;
		cont_self_opt[zfxt_xh]=zhfxt_his_time;
		cont_self_opt_delay[zfxt_xh]=0;
		cont0[zfxt_xh]=fz0_time;
		aopoint[nao[4]].av=max((gmj_ao_his[zfxt_xh][1]+fzloop[fz_loop0].fz[4][3]*fzloop[fz_loop0].fzst[9]),ao4_initial_value);
	}

	 
	//解除自寻优：一键停、磨停、给煤机停
	if(2==mgm_loop_mod[zfxt_xh] || 0==cont_mmj_run[zfxt_xh] || 0==cont_gmj_run[zfxt_xh]){cont_self_opt[zfxt_xh]=0;cont_self_opt_delay[zfxt_xh]=0;}
	if(0!=cont_self_opt_delay[zfxt_xh])cont_self_opt[zfxt_xh]=0;//寻优完成后必须过一段时间才可以再次寻优，2017-04-12，川维

	//自寻优控制
	opt_result=0; mdl_max=0.0; imdl_max=-1;  
	if(cont_self_opt[zfxt_xh]>0 && cont_mmj_run[zfxt_xh]>(3*y0_aver_time)){
        	   
	    k=zhfxt_his_time-cont_self_opt[zfxt_xh];//寻优开始时刻
		
		//寻优初期，不记录电流最大值
		if(k<(fz0_time/2)){
			for(i=0;i<zhfxt_his_time;i++)mdl_aver_his[zfxt_xh][i]=mdl_aver_his[zfxt_xh][0];
		}

		//寻找磨电流最大点
		for(i=0;i<(k+1);i++){
			if(mdl_max<mdl_aver_his[zfxt_xh][i]){//最大点
				mdl_max=mdl_aver_his[zfxt_xh][i];
				imdl_max=i;
			}
		}
		
		//寻优结束判断
		bb=mdl_max-mdl_aver_his[zfxt_xh][0]; 
		if(0==i_opu_limit_time[zfxt_xh] && imdl_max>y0_aver_time && bb>xz[xz_xh].xz[7])opt_result=1;//找到最优点：磨电流上升，达到最高后又开始下降。
		else if(e1>-fzloop[fz_loop1].fzst[4])                 opt_result=2; //系统负压高，  结束寻优
		else if(cont_mwd_low[zfxt_xh]>(short)xz[xz_xh].xz[21])opt_result=3; //长时间温度低，结束寻优，
		
		if(opt_result>0){
			cont0[zfxt_xh]=0;
			cont_self_opt[zfxt_xh]=0;
			SP[nsp0]=aipoint[ny0].av;
			e0=SP[nsp0]-aipoint[ny0].av;
			e0_1[zfxt_xh]=e0;
			
			//系统负压高，退出寻优，减煤
			if(2==opt_result){
			    if(     cont_cfyl_low[zfxt_xh]>=4000)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[4][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_cfyl_low[zfxt_xh]>=2500)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[3][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_cfyl_low[zfxt_xh]>=1500)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[2][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_cfyl_low[zfxt_xh]>=600) aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
			}
			
			//温度低，退出寻优，减煤
			if(3==opt_result){
			    if(     cont_mwd_low[zfxt_xh]>=4000)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[4][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_mwd_low[zfxt_xh]>=2500)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[3][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_mwd_low[zfxt_xh]>=1500)aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[2][3]*fzloop[fz_loop1].fzst[9];
				else if(cont_mwd_low[zfxt_xh]>=600) aopoint[nao[4]].av=aopoint[nao[4]].av+fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
			}
			
			ai_run_h[ny0]=mdl_max;//记录磨电流最大值
		}
		else{//未找到最优点，继续寻优
			if(1==cont_self_opt[zfxt_xh]){
				cont_self_opt[zfxt_xh]=2;
			    if((zhfxt_his_time-1)==imdl_max)mdl_aver_his[zfxt_xh][zhfxt_his_time-2]=mdl_max;
			}
		}
	}
	
	//磨煤机稳定运行状态下，记录磨电流最大值。2018-10-04大庆#5炉
	if(0==mgm_loop_mod[zfxt_xh] && cont_mmj_run[zfxt_xh]>3600  && 0==cont_self_opt[zfxt_xh] && 0==cont_self_opt_delay[zfxt_xh]  && 
	   0==gmj_dmi[zfxt_xh]      && 0==myl_state[zfxt_xh]       && 0==mwd_state[zfxt_xh]     && msf_yd>0.0                       &&
	   e1<-fzloop[fz_loop1].fzst[4] && cont_gmj_run[zfxt_xh]>1800)
	   ai_run_h[ny0]=max(ai_run_h[ny0],mdl_aver_his[zfxt_xh][0]);

	
	//工作点右迁时（寻优）的磨电流e0偏差计算
	if(cont_self_opt[zfxt_xh]>0){
		if(0==cont_self_opt_1[zfxt_xh])SP[nsp0]=ai_run_h[ny0];
		bb=0.5*(fzloop[fz_loop0].fzst[0]+fzloop[fz_loop0].fzst[1]);
		SP[nsp0]=max(SP[nsp0],(aipoint[ny0].av+bb));
	    e0=SP[nsp0]-aipoint[ny0].av;
	}
	
	if(0!=cont_self_opt_1[zfxt_xh] && 0==cont_self_opt[zfxt_xh])cont0[zfxt_xh]=0; //寻优结束，立即调节
	
	//自动模拟实验
	if(auto_test_1<1 && auto_test>=1){
        SetDO(ndo_pfj[0],1); SetDO(ndo_pfj[1],0);
		SetDO(ndo_mmj[0],1); SetDO(ndo_mmj[1],0);
		SetDO(ndo_gmj[0],1); SetDO(ndo_gmj[1],0);
	}

	//计算回路手自动
	if(auto_flag==sd[4]){
		if(cont_y0_erro[zfxt_xh]>10 || -56==aipoint[ny0].nRet){//y0故障
			sd[4]=manu_flag;
			loop[iloop].wCutWarn=32;
		}
		if(cont_y1_erro[zfxt_xh]>10 || -56==aipoint[ny1].nRet){//y1故障
			sd[4]=manu_flag;
			loop[iloop].wCutWarn=33;
		}
		if(cont_mmj_run_1[zfxt_xh]>0 && 0==cont_mmj_run[zfxt_xh])sd[4]=manu_flag;//磨煤机停止
		if(first_call_con_1<2){    
			if(manu_flag==msf_loop_auto[zfxt_xh] && 0==mgm_loop_mod[zfxt_xh]){//磨送风手动联锁
				sd[4]=manu_flag;
			    loop[iloop].wCutWarn=40;
			}
		}
	}
	
	if(bpq_run<1 && mgm_loop_mod[zfxt_xh]<1)sd[6]=manu_flag;//变频器停止，变频AO切手动

	if(pid_test>0){msf_yd=50; myl_state[zfxt_xh]=0; mwd_state[zfxt_xh]=0;}

	if(ai_run_h[nfw[4]]>(fw4_h_1[zfxt_xh]+0.1) && e0>0.0)e0_1[zfxt_xh]=0;//恢复给煤上限，快速调节2019-11-15川维

	//自动控制
	for(i=0;i<10;i++)du[i]=0.0;du_pr=0.0;
	if(auto_flag==sd[4]){
		//磨温度、粗分压力均有裕度，增加磨电流给定值
	    if(cont_self_opt[zfxt_xh]>0 || mgm_loop_mod[zfxt_xh]!=0)cont_sp0[zfxt_xh]=10;
		bb=max(1.0,xz[xz_xh].xz[9]); 
	    if(msf_yd>bb && cfyl_state[zfxt_xh]>1 && 0==cont_sp0[zfxt_xh] && (e0*(1-2.0*optimal_area))<0.5
		   && cont_mmj_run[zfxt_xh]>zhfxt_start_time && ao_top[4]<1){
			if(0==optimal_area)SP[nsp0]=max(SP[nsp0],aipoint[ny0].av);
			else               SP[nsp0]=min(SP[nsp0],aipoint[ny0].av);
			SP[nsp0]=SP[nsp0]+xz[xz_xh].xz[22]*(1.0-2.0*optimal_area)*(short)(msf_yd/bb);
			if(cfyl_state[zfxt_xh]>3)aa=1.0;
			else                     aa=0.50;
			if(1==optimal_area)aa=max(xz[xz_xh].xz[22],(0.3*aa));//优化区，限制加煤幅度
			if(0==optimal_area)SP[nsp0]=min(SP[nsp0],(aipoint[ny0].av+aa));
			else               SP[nsp0]=max(SP[nsp0],(aipoint[ny0].av-aa));
			cont_sp0[zfxt_xh]=fz0_time;
		}

		if(cont_self_opt[zfxt_xh]>0){//自寻优控制
			e0_1[zfxt_xh]=e0;
			if(180==cont_mmj_run[zfxt_xh])aopoint[nao[4]].av=ao4_initial_value;
		    else if(cont_mmj_run[zfxt_xh]<fz0_time && msf_yd>0.0){//启磨初期，逐渐加给煤
				if(300==cont_mmj_run[zfxt_xh])du[4]=0.40*ao4_initial_value_rest;
			    if(500==cont_mmj_run[zfxt_xh])du[4]=0.30*ao4_initial_value_rest;
			    if(700==cont_mmj_run[zfxt_xh])du[4]=0.20*ao4_initial_value_rest;
			    if(900==cont_mmj_run[zfxt_xh])du[4]=0.10*ao4_initial_value_rest;
			}
			else if(0==cont0[zfxt_xh] && msf_yd>0.0){//寻优初期过后，进入稳态寻优
				du[4]=fuzzy(fz_loop0, e0, de0_fz);
				if(mdl_max>(mdl_aver_his[zfxt_xh][0]+xz[xz_xh].xz[7]))                 du[4]=min(0.0,du[4]);//寻优电流下降OK、时间限制未到，不加煤
				if(mdl_max>mdl_aver_his[zfxt_xh][0] && de0_fz>fzloop[fz_loop0].fzst[6])du[4]=min(0.0,du[4]);//磨电流越过最大值、下降快，不加煤
				if(fabs(du[4])>0.00001)cont0[zfxt_xh]=fz0_time;
				else                   cont0[zfxt_xh]=0;
			}
		}
		else{ //非寻优控制，调节给煤AO控制磨电流跟踪给定值
			k=(short)(1.5*fz0_time);
			if(0==optimal_area && cont_mmj_run[zfxt_xh]<k){ //非优化区，一键启磨
				e0_1[zfxt_xh]=e0;
				if(msf_yd>10.0 && e1<-(1.5*fzloop[fz_loop1].fzst[4])){
					if(     cont_mmj_run[zfxt_xh]>900)aopoint[nao[4]].av=1.00*ai_run_h[nfw[4]];
					else if(cont_mmj_run[zfxt_xh]>730)aopoint[nao[4]].av=0.98*ai_run_h[nfw[4]];
					else if(cont_mmj_run[zfxt_xh]>590)aopoint[nao[4]].av=0.95*ai_run_h[nfw[4]]; 
					else if(cont_mmj_run[zfxt_xh]>450)aopoint[nao[4]].av=0.90*ai_run_h[nfw[4]];
					else if(cont_mmj_run[zfxt_xh]>300)aopoint[nao[4]].av=0.85*ai_run_h[nfw[4]]; 
				    else if(cont_mmj_run[zfxt_xh]>180)aopoint[nao[4]].av=0.75*ai_run_h[nfw[4]];
					if(mwd_state[zfxt_xh]>0 && det_mwd>-0.1)aopoint[nao[4]].av=ai_run_h[nfw[4]];
				}
				else{
					if(cont_mmj_run[zfxt_xh]>(2*qm_data_time))aopoint[nao[4]].av=0.70*ai_run_h[nfw[4]];
				    if((k-1)==cont_mmj_run[zfxt_xh])          aopoint[nao[4]].av=0.85*ai_run_h[nfw[4]];
				}
			}
			else{//启磨结束，正常调节
				if(0==cont0[zfxt_xh]){
					cont0[zfxt_xh]=(short)max(0,pidloop[pid_loop0].pid[4]);
				    aa=1-2.0*optimal_area;
				    du[4]=pid(aa*pidloop[pid_loop0].pid[0],pidloop[pid_loop0].pid[1],
			                     pidloop[pid_loop0].pid[2],pidloop[pid_loop0].pid[3],
			                     pidloop[pid_loop0].pid[4],pidloop[pid_loop0].pid[5],
			                     pidloop[pid_loop0].pid[6],pidloop[pid_loop0].pid[7],
			                     pidloop[pid_loop0].pid[8],&e0, &e0_1[zfxt_xh], &ud0_1[zfxt_xh]);
			    }
			    du[4]=du[4]+fb0+fb1;
			}
            
			if(msf_yd<0.0)du[4]=min(0.0,du[4]);//风裕度小，不加煤

			//磨温度高、电流小、送风裕度大、粗分压力高，不减煤。2019-11-03川维
			aa=1.0-2.0*optimal_area;
			if(mwd_state[zfxt_xh]>0 && (e0*aa)>0.5 && msf_yd>xz[xz_xh].xz[9] && e1<-(2.0*fzloop[fz_loop1].fzst[4]))du[4]=max(0.0,du[4]);

			//温度低，强制减煤
			if(cont_mwd_low_1[zfxt_xh]<force_dec_time  && cont_mwd_low[zfxt_xh]>=force_dec_time){
				du[4]=du[4]+fzloop[fz_loop1].fz[0][3]*fzloop[fz_loop1].fzst[9];
				if(0==optimal_area)SP[nsp0]=min(aipoint[ny0].av,SP[nsp0]);//非优区，减电流给定值
				else               SP[nsp0]=max(aipoint[ny0].av,SP[nsp0]);//优化区，加电流给定值
                e0_1[zfxt_xh]=SP[nsp0]-aipoint[ny0].av;
			}
			if(cont_mwd_low_1[zfxt_xh]<600   && cont_mwd_low[zfxt_xh]>=600) du[4]=du[4]+fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
			if(cont_mwd_low_1[zfxt_xh]<1200  && cont_mwd_low[zfxt_xh]>=1200)du[4]=du[4]+fzloop[fz_loop1].fz[2][3]*fzloop[fz_loop1].fzst[9];
			if(cont_mwd_low_1[zfxt_xh]<2000  && cont_mwd_low[zfxt_xh]>=2000)du[4]=du[4]+fzloop[fz_loop1].fz[3][3]*fzloop[fz_loop1].fzst[9];
			if(cont_mwd_low_1[zfxt_xh]<3000  && cont_mwd_low[zfxt_xh]>=3000)du[4]=du[4]+fzloop[fz_loop1].fz[4][3]*fzloop[fz_loop1].fzst[9];
			
			//粗分压力低，强制减煤
			if(cont_cfyl_low_1[zfxt_xh]<force_dec_time  && cont_cfyl_low[zfxt_xh]>=force_dec_time){
				du[4]=du[4]+fzloop[fz_loop1].fz[0][3]*fzloop[fz_loop1].fzst[9];
				if(0==optimal_area)SP[nsp0]=min(aipoint[ny0].av,SP[nsp0]);//非优区，减电流给定值
				else               SP[nsp0]=max(aipoint[ny0].av,SP[nsp0]);//优化区，加电流给定值
                e0_1[zfxt_xh]=SP[nsp0]-aipoint[ny0].av;
			}
			if(cont_cfyl_low_1[zfxt_xh]<600  && cont_cfyl_low[zfxt_xh]>=600) du[4]=du[4]+fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
			if(cont_cfyl_low_1[zfxt_xh]<1200 && cont_cfyl_low[zfxt_xh]>=1200)du[4]=du[4]+fzloop[fz_loop1].fz[2][3]*fzloop[fz_loop1].fzst[9];
			if(cont_cfyl_low_1[zfxt_xh]<2000 && cont_cfyl_low[zfxt_xh]>=2000)du[4]=du[4]+fzloop[fz_loop1].fz[3][3]*fzloop[fz_loop1].fzst[9];
			if(cont_cfyl_low_1[zfxt_xh]<3000 && cont_cfyl_low[zfxt_xh]>=3000)du[4]=du[4]+fzloop[fz_loop1].fz[4][3]*fzloop[fz_loop1].fzst[9];
		}

		//磨温度、系统压力恢复正常：恢复给煤量,同时修正SP0——非优区减小，优化区增加
		if(0==cont_mwd_low[zfxt_xh] && 0==cont_cfyl_low[zfxt_xh]){
			if(cont_mwd_low_1[zfxt_xh]>=force_dec_time || cont_cfyl_low_1[zfxt_xh]>=force_dec_time){
				aa=mdl_aver_his[zfxt_xh][0]-mdl_aver_his[zfxt_xh][y0_aver_time];
				if(0==optimal_area && aa<-0.01){
					aopoint[nao[4]].av=gmj_ao_his[zfxt_xh][cont_wdyl_low[zfxt_xh]];
				    SP[nsp0]=SP[nsp0]-xz[xz_xh].xz[22];
                    SP[nsp0]=min(SP[nsp0],(aipoint[ny0].av+0.5));
                    SP[nsp0]=max(SP[nsp0],(aipoint[ny0].av-0.5));
				}
				if(1==optimal_area && aa>-fzloop[fz_loop0].fzst[5]){
					aopoint[nao[4]].av=gmj_ao_his[zfxt_xh][cont_wdyl_low[zfxt_xh]];
				    SP[nsp0]=SP[nsp0]+xz[xz_xh].xz[22];
                    SP[nsp0]=min(SP[nsp0],(aipoint[ny0].av+0.8));
                    SP[nsp0]=max(SP[nsp0],(aipoint[ny0].av-0.8));
				}
			}
		}
        
		//粗分压力接近下限，不加煤；超过下限，减煤到0。
	    if(e1>-fzloop[fz_loop1].fzst[4] && cont_mmj_run[zfxt_xh]>5*qm_data_time && mgm_loop_mod[zfxt_xh]<1)du[4]=min(0.0,du[4]);
	    if(e1> fzloop[fz_loop1].fzst[4] && mgm_loop_mod[zfxt_xh]<1 && cont_cfyl_low[zfxt_xh]>60)du[4]=-aopoint[nao[4]].av;//=max(aopoint[nao[4]].fLimitLow,ai_run_l[nfw[4]]);


		if(first_call_ctrl_delay[zfxt_xh]>0 || gmj_dmi[zfxt_xh]>0)du[4]=0.0;//启动程序、断煤，给煤保持

		//排入口温度低，减煤；温度回复后，转速也恢复原值
		if(aipoint[nai_prkwd[zfxt_xh]].av<aipoint[nai_prkwd[zfxt_xh]].fCutLow && cont_gmj_run[zfxt_xh]>qm_data_time){
			if(0==cont_gm_prwd[zfxt_xh]){
				cont_gm_prwd[zfxt_xh]=(short)(1.5*fz1_time);
				du[4]=fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
			}
			du[4]=min(0.0,du[4]);
		}
		//排入口温度恢复，恢复给煤AO
		if(aipoint[nai_prkwd[zfxt_xh]].av>(aipoint[nai_prkwd[zfxt_xh]].fCutLow+2.0) && cont_gm_prwd[zfxt_xh]>0 && cont_gm_prwd[zfxt_xh]<fz1_time){
			du[4]=du[4]-fzloop[fz_loop1].fz[1][3]*fzloop[fz_loop1].fzst[9];
		    cont_gm_prwd[zfxt_xh]=0;
		}

		if(0==cont_gmj_run[zfxt_xh])du[4]=0.0;
	}
	else{ //回路为手动控制状态
		e0_1[zfxt_xh]=e0;
		ud0_1[zfxt_xh]=0.0;
		e_myl_1[zfxt_xh]=e_myl;
		ud_myl_1[zfxt_xh]=0.0;
		for(i=0;i<5;i++)du[i]=0.0;
		cont0[zfxt_xh]=0;
		cont1[zfxt_xh]=0;
		i_opu_limit_time[zfxt_xh]=0;
		cont_self_opt[zfxt_xh]=0;
		cont_self_opt_delay[zfxt_xh]=0;
		cont_gm_prwd[zfxt_xh]=0;
		cont_mwd_low[zfxt_xh]=0;
		cont_cfyl_low[zfxt_xh]=0;
		cont_sp0[zfxt_xh]=0;
	}
	
	if(cont_gmj_run[zfxt_xh]<1 || cont_mmj_run[zfxt_xh]<1)cont_gm_prwd[zfxt_xh]=0;
	
	
	//计算控制输出
	if(auto_flag==sd[4] && 0==mgm_loop_mod[zfxt_xh]){
		aopoint[nao[4]].av=aopoint[nao[4]].av+du[4];//正常调节
		aa=max(aopoint[nao[4]].fLimitLow,aipoint[nfw[4]].fRunLow);
		bb=min(aopoint[nao[4]].fLimitHigh,aipoint[nfw[4]].fRunHigh);
		if(gmj_dmi[zfxt_xh]>0)bb=aopoint[nao[4]].fLimitHigh;//断煤，放开上限，司炉在不解自动时上拉给煤机n，消除卡塞。川维2019-06-15
	    aopoint[nao[4]].av=max(aopoint[nao[4]].av,aa);//下限限制
	    aopoint[nao[4]].av=min(aopoint[nao[4]].av,bb);//上限限制
	}

	//热风送粉，启给煤机后，逐渐开排入口门nao[5]到上限
	for(i=5;i<7;i++){
		if(auto_flag==sd[i]){
			if(zhifxt_type>0 && mgm_loop_mod[zfxt_xh]<1 && cont_gmj_run[zfxt_xh]>0){
				aopoint[nao[i]].av=aopoint[nao[i]].av+0.01*ai_run_h[nfw[i]];
			    aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);
				if(1==ao_top[i])sd[i]=manu_flag;
			}
		}
	}
    if(manu_flag==sd[5] && manu_flag==sd[6])cont_prkm[zfxt_xh]=0;					

	//一键启、停制粉系统
	kkk=0;jjj=0;
	if((2==mgm_loop_mod_1[zfxt_xh] && 1==mgm_loop_mod[zfxt_xh]) || (1==mgm_loop_mod_1[zfxt_xh] && 2==mgm_loop_mod[zfxt_xh]))mgm_loop_mod[zfxt_xh]=0;
    if(mgm_loop_mod[zfxt_xh]!=2){
		cont_stop_gmj[zfxt_xh]=0;
		cont_stop_pfj[zfxt_xh]=0;
		if(ndi_allow_stop_mmj1>=0)dipoint[ndi_allow_stop_mmj1].dv=0;
		if(ndi_allow_stop_mmj2>=0)dipoint[ndi_allow_stop_mmj2].dv=0;
		if(ndi_allow_stop_pfj>=0)dipoint[ndi_allow_stop_pfj].dv=0;
		SP[nsp_stop_mmj]=0.0;
	}
	
	scfm_num=(short)xz[xz_xh].xz[28];//三次风门数量
	    
	//停制粉
	stop_pfj=0;
	if(2==mgm_loop_mod[zfxt_xh]){
		cont_stop_gmj[zfxt_xh]++; if(cont_stop_gmj[zfxt_xh]>(zhfxt_his_time-1))cont_stop_gmj[zfxt_xh]=zhfxt_his_time-1;
		//减给煤机转速
		aa=0.6*ai_run_h[nfw[4]];
		if(auto_flag==sd[4]){
			if(cont_stop_gmj[zfxt_xh]<(zhfxt_his_time-1)){
				aopoint[nao[4]].av=aopoint[nao[4]].av-xz[xz_xh].xz[16]*gmj_ao_his[zfxt_xh][cont_stop_gmj[zfxt_xh]];
			    aa=min(aa,0.6*gmj_ao_his[zfxt_xh][cont_stop_gmj[zfxt_xh]]);
			}
			else aopoint[nao[4]].av=aopoint[nao[4]].av-xz[xz_xh].xz[16]*ai_run_h[nfw[4]];
			if(aopoint[nao[4]].av<(0.05*ai_run_h[nfw[4]]))aopoint[nao[4]].av=aopoint[nao[4]].fLimitLow;
		}
		if(gmj_ao_his[zfxt_xh][2]>aa && gmj_ao_his[zfxt_xh][0]<aa)cont_close_rfm_when_stop[zfxt_xh]=200;//给煤减到一半时，关热开冷

		//停给煤机；启动计时，准备停磨煤机
	    if(cont_gmj_run[zfxt_xh]>0 && ao_top[4]<0 && auto_flag==sd[4]){
		    SetDO(ndo_gmj[0],0);
		    SetDO(ndo_gmj[1],1);
		    cont_stop_gmj[zfxt_xh]=1;
			sd[4]=manu_flag;
		}

        //非优区运行，给煤机停止后，(1)关排入门；（2）热风门不开
		if(0==cont_gmj_run[zfxt_xh] && 0==optimal_area){
			if(auto_flag==sd[5] && aopoint[nao[5]].av>(xz[xz_xh].xz[25]*ai_run_h[nfw[5]]))aopoint[nao[5]].av=aopoint[nao[5]].av-0.3;                //关排入门70%
			if(auto_flag==sd[1] && (myl_state[zfxt_xh]>=-2 && mwd_state[zfxt_xh]>=0))aopoint[nao[1]].av=min(rfm_his[zfxt_xh][1],aopoint[nao[1]].av);//热风门不开
		}

        //电流拉平或抽粉时间到，向opu申请停磨，回复4-不停；2-停
		if(cont_stop_gmj[zfxt_xh]>180 && 0==cont_gmj_run[zfxt_xh] && cont_mmj_run[zfxt_xh]>0){//停给煤机后抽粉时间到
			mdl_max=-10000.0;
		    for(i=0;i<cont_stop_gmj[zfxt_xh];i++)mdl_max=max(mdl_max, mdl_aver_his[zfxt_xh][i]);//抽粉期间电流最大值
			if((fabs(de0_fz)<xz[xz_xh].xz[14] && (mdl_max-mdl_aver_his[zfxt_xh][0])>1.5)   //电流拉平、下降1.5
			    || mdl_aver_his[zfxt_xh][0]<aipoint[ny0].fCutLow){                    //电流<热工联锁保护值，防止空磨损坏磨内瓦
				if(ndi_allow_stop_mmj2>=0){//磨电流拉平后，申请停磨的DI点
					dipoint[ndi_allow_stop_mmj2].dv=1;//向OPU发出停磨申请
					if(2==(short)SP[nsp_stop_mmj]){
						if(ndo_gyyb[0]>=0 && 0==gyyb_run[zfxt_xh]){//启高压油泵
							for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],1); SetDO(ndo_gyyb[2*i+1],0);}
						}
					    if(gyyb_run[zfxt_xh]>30){SetDO(ndo_mmj[0],0);SetDO(ndo_mmj[1],1);SP[nsp_stop_mmj]=4;}
					}
				}
		    	else{//不需OPU确认，直接停磨
			    	if(ndo_gyyb[0]>=0 && 0==gyyb_run[zfxt_xh]){//启高压油泵
						for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],1); SetDO(ndo_gyyb[2*i+1],0);}
				    }
				    if(gyyb_run[zfxt_xh]>30){SetDO(ndo_mmj[0],0);SetDO(ndo_mmj[1],1);SP[nsp_stop_mmj]=4;}
				}
			}
			else if(cont_stop_gmj[zfxt_xh]>(short)max(181,xz[xz_xh].xz[17])){//抽粉时间到，但磨电流未拉平
				if(ndi_allow_stop_mmj1>=0){//抽粉时间到，申请停磨的DI点
					if(4==(short)SP[nsp_stop_mmj])dipoint[ndi_allow_stop_mmj1].dv=0;        //不向OPU发出停磨申请
				    else                          dipoint[ndi_allow_stop_mmj1].dv=1;        //  向OPU发出停磨申请
		            if(2==(short)SP[nsp_stop_mmj]){
						if(ndo_gyyb[0]>=0 && 0==gyyb_run[zfxt_xh]){//启高压油泵
							for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],1); SetDO(ndo_gyyb[2*i+1],0);}
						}
					    if(gyyb_run[zfxt_xh]>30){SetDO(ndo_mmj[0],0);SetDO(ndo_mmj[1],1);SP[nsp_stop_mmj]=4;}
					}
				}
			}
		}
		            
		if(1==do_mmj_1[zfxt_xh] && 0==dopoint[ndo_mmj[0]].dv)ai_run_l[ny0]=mdl_aver_his[zfxt_xh][0];//记录停磨时的最低电流

		if(cont_mmj_run_1[zfxt_xh]>0 && 0==cont_mmj_run[zfxt_xh]){cont_stop_gmj[zfxt_xh]=1;cont_prkm[zfxt_xh]=0;}

		//停排条件：磨煤机停止后，延时xz[18]秒，关再循环，询问，关排入口门
		j=(short)max(5,xz[xz_xh].xz[18]);//停磨后再抽粉时间，清理管道残粉
		if(0==cont_mmj_run[zfxt_xh] && cont_stop_gmj[zfxt_xh]>=j){        //磨煤机停后抽粉时间到
			if(auto_flag==sd[3])aopoint[nao[3]].av=aopoint[nao[3]].av-2.0;//关再循环门
			if(ao_top[3]<0 || manu_flag==sd[3])stop_pfj=1;                //再循环已关，允许停排粉机
            cont_stop_gmj[zfxt_xh]=j;
		}

		//再循环全关后，与OPU互动是否可以停排粉机：清理木块用
		if(ndi_allow_stop_pfj>=0){
			if(1==stop_pfj)                           dipoint[ndi_allow_stop_pfj].dv=1; //向OPU发出可停排申请
			if(3==(short)SP[nsp_stop_mmj]){stop_pfj=1;dipoint[ndi_allow_stop_pfj].dv=0;}
			else                           stop_pfj=0;
		}

        if(zhifxt_type>0){//热风送粉
			if(1==stop_pfj){
                //先关变频
				if(auto_flag==sd[6]){
					aa=aipoint[nfw[6]].fLimitHigh-aipoint[nfw[6]].fLimitLow;
				    aopoint[nao[6]].av=aopoint[nao[6]].av-0.015*aa;
				    if(aopoint[nao[6]].av<0.1)j=1;
				    else                      j=0;
				}
				else j=1;
                //后关排入门
				if(auto_flag==sd[5] && 1==j){
					if(1==bpq_run)                    aopoint[nao[5]].av=aopoint[nao[5]].av-5.0;//变频器运行，快关
					else{
						if(     aopoint[nao[5]].av>85)aopoint[nao[5]].av=aopoint[nao[5]].av-2.0;
					    else if(aopoint[nao[5]].av>70)aopoint[nao[5]].av=aopoint[nao[5]].av-1.0; 
					    else if(aopoint[nao[5]].av>50)aopoint[nao[5]].av=aopoint[nao[5]].av-0.8; 
					    else if(aopoint[nao[5]].av>30)aopoint[nao[5]].av=aopoint[nao[5]].av-0.7; 
					    else if(aopoint[nao[5]].av>20)aopoint[nao[5]].av=aopoint[nao[5]].av-0.6; 
					    else if(aopoint[nao[5]].av>5) aopoint[nao[5]].av=aopoint[nao[5]].av-0.5; 
					    else                          aopoint[nao[5]].av=0.0; 
					}
				}
                //同时关温风门，防止磨入口打正压
				if(auto_flag==sd[0] && myl_state[zfxt_xh]>=-2){
					if(     aopoint[nao[0]].av>70)aopoint[nao[0]].av=aopoint[nao[0]].av-3.0;
					else if(aopoint[nao[0]].av>50)aopoint[nao[0]].av=aopoint[nao[0]].av-2.0;                    
					else if(aopoint[nao[0]].av>30)aopoint[nao[0]].av=aopoint[nao[0]].av-1.5;                    
					else if(aopoint[nao[0]].av>10)aopoint[nao[0]].av=aopoint[nao[0]].av-1.0;
					else                          aopoint[nao[0]].av=0.0;
				}
		       
				//排入门全关，设立延时停排时间，继续抽粉
				if(prkmao_his[zfxt_xh][2]>fmsc[5] && aopoint[nao[5]].av<fmsc[5]){aopoint[nao[5]].av=0.0;cont_stop_pfj[zfxt_xh]=10;}
			}
			
    	    if(cont_stop_pfj[zfxt_xh]>5 && cont_stop_pfj[zfxt_xh]<8 && 1==bpq_run)         {SetDO(ndo_bpq[0],0); SetDO(ndo_bpq[1],1);}//停变频器
			if(cont_stop_pfj[zfxt_xh]>0 && cont_stop_pfj[zfxt_xh]<3 && 1==pfj_run[zfxt_xh]){SetDO(ndo_pfj[0],0); SetDO(ndo_pfj[1],1);}//停排粉机
		    if(0==cont_mmj_run[zfxt_xh]){
			    if(auto_flag==sd[1])aopoint[nao[1]].av=aopoint[nao[1]].av-0.5;            //关热风门
			    if(auto_flag==sd[2])aopoint[nao[2]].av=min(95.0,(aopoint[nao[2]].av+1.0));//开冷风门
		        //热全关、冷全开、温度高，关温风门降温，2018-10-15大庆
				if(ao_top[1]<0 && ao_top[2]>0 && 1==sd[0] && mwd_state[zfxt_xh]>0 && 0==cont_wfm_ctrol[zfxt_xh]){
					aopoint[nao[0]].av=aopoint[nao[0]].av-10.0;
                    cont_wfm_ctrol[zfxt_xh]=120;
				}
			}
		    
			//停排后的风门处理：关三次热风门、开三次冷风门、关吸潮门、关给煤机出口门
			if(0==pfj_run[zfxt_xh]){
				if(auto_flag==sd[0])aopoint[nao[0]].av=0.0;//关温风门
				if(auto_flag==sd[3]){
					if(mwd_state[zfxt_xh]<0)          aopoint[nao[3]].av=0.0;  //温度低，关再循环门
					else{cont_open_zxhm[zfxt_xh]=3600;aopoint[nao[3]].av=50.0;}//温度高，开再循环门
				}
			    if(nao[7]>=0)       aopoint[nao[7]].av=0.0;//关混合门AO点
				else if(ndo_hhfm[zfxt_xh]>=0){SetDO(ndo_hhfm[zfxt_xh],0); SetDO((ndo_hhfm[zfxt_xh]+1),1);}//关混合门DO点
				
				for(i=0;i<scfm_num;i++){
				    j=ids[ids_xh].PointID[8];//#1三次热风门
					if(type_ao==ids[ids_xh].PointType[8]  && j>=0 && (j+i)<ao_num)  {k=j+i;   aopoint[k].av=0.0;}         //AO点，关三次热风门
					if(type_do==ids[ids_xh].PointType[8]  && j>=0 && (j+2*i)<do_num){k=j+2*i; SetDO(k,0); SetDO((k+1),1);}//DO点，关三次热风门
					
				    j=ids[ids_xh].PointID[9];//#1三次冷风门
					if(type_ao==ids[ids_xh].PointType[9]  && j>=0 && (j+i)<ao_num)  {k=j+i;   aopoint[k].av=95;}          //AO点，开三次冷风门
					if(type_do==ids[ids_xh].PointType[9]  && j>=0 && (j+2*i)<do_num){k=j+2*i; SetDO(k,1); SetDO((k+1),0);}//DO点，开三次冷风门
				}
				
				j=ids[ids_xh].PointID[10];//#1吸潮门
				for(i=0;i<2;i++){
					if(type_ao==ids[ids_xh].PointType[10] && j>=0 && (j+i)<ao_num)  {k=j+i;   aopoint[k].av=0.0;}         //AO点，关吸潮管
					if(type_do==ids[ids_xh].PointType[10] && j>=0 && (j+2*i)<do_num){k=j+2*i; SetDO(k,0); SetDO((k+1),1);}//DO点，关吸潮管
				}
				
				j=ids[ids_xh].PointID[15];i=0;//给煤机出口门
				if(type_ao==ids[ids_xh].PointType[10] && j>=0 && (j+i)<ao_num)  {k=j+i;   aopoint[k].av=0.0;}         //AO点，关给煤出口
				if(type_do==ids[ids_xh].PointType[10] && j>=0 && (j+2*i)<do_num){k=j+2*i; SetDO(k,0); SetDO((k+1),1);}//DO点，关给煤出口

				mgm_loop_mod[zfxt_xh]=0;
     			fqdwf_over[zfxt_xh]=100;
		    }

			//抽粉时，当磨入口风门不能调节入口压力时，调节排入口门（变频）控制磨入口压力。
			if(0==stop_pfj && (auto_flag==sd[5] || auto_flag==sd[6])){
				if(0==cont_prkm[zfxt_xh]){
					if(cont_mmj_run[zfxt_xh]>0){//磨运行，配合温冷再风门，类FUZZY控制磨入口压力
//						if(ao_top[0]>0 && ao_top[2]>0 && ao_top[3]>0myl_state[zfxt_xh]<=-4){
						if(ao_top[2]>0 && myl_state[zfxt_xh]<=-4){//2019-11-04川维
							k=-myl_state[zfxt_xh]-4; 
							if(k>4)k=4;
                            aa=-fzloop[fz_loop1].fz[k][3]*xz[xz_xh].xz[12];
							if((myl_his[zfxt_xh][0]-myl_his[zfxt_xh][5])>(0.3*fzloop[fz_loop1].fzst[5]))aa=0.0;
							if(auto_flag==sd[6] && 1==bpq_run){//排入口变频自动
								aopoint[nao[6]].av=aopoint[nao[6]].av+aa*(aopoint[nao[6]].fLimitHigh-aopoint[nao[6]].fLimitLow)*0.01;
				                aopoint[nao[6]].av=max(aopoint[nao[6]].av,ai_run_l[nfw[6]]);
                                aopoint[nao[6]].av=min(aopoint[nao[6]].av,ai_run_h[nfw[6]]);
				                cont_prkm[zfxt_xh]=myl_fz_time[zfxt_xh];
							}
							else if(auto_flag==sd[5]){//排入口风门自动
								aopoint[nao[5]].av=aopoint[nao[5]].av+aa; 
				                aopoint[nao[5]].av=max(aopoint[nao[5]].av,ai_run_l[nfw[5]]);
                                aopoint[nao[5]].av=min(aopoint[nao[5]].av,ai_run_h[nfw[5]]);
				                cont_prkm[zfxt_xh]=myl_fz_time[zfxt_xh];
							}
						}
					}
					else{//磨停止，PID快速控制磨入口压力，防止清理木壳时打正压伤人
       					if(auto_flag==sd[6] && 1==bpq_run){
							cont_prkm[zfxt_xh]=(short)max(0,pidloop[pid_loop2].pid[4]);
					        du_pr=pid(pidloop[pid_loop2].pid[0],pidloop[pid_loop2].pid[1],
			                          pidloop[pid_loop2].pid[2],pidloop[pid_loop2].pid[3],
			                          pidloop[pid_loop2].pid[4],pidloop[pid_loop2].pid[5],
			                          pidloop[pid_loop2].pid[6],pidloop[pid_loop2].pid[7],
			                          pidloop[pid_loop2].pid[8],&e_myl, &e_myl_1[zfxt_xh], &ud_myl_1[zfxt_xh]);
						
						    aopoint[nao[6]].av=aopoint[nao[6]].av+du_pr;
				            aopoint[nao[6]].av=max(aopoint[nao[6]].av,0.5*ai_run_l[nfw[6]]);
                            aopoint[nao[6]].av=min(aopoint[nao[6]].av,ai_run_h[nfw[6]]);
					    }
						else if(auto_flag==sd[5]){//排入口风门自动
						    cont_prkm[zfxt_xh]=(short)max(0,pidloop[pid_loop1].pid[4]);
					        du_pr=pid(pidloop[pid_loop1].pid[0],pidloop[pid_loop1].pid[1],
			                          pidloop[pid_loop1].pid[2],pidloop[pid_loop1].pid[3],
			                          pidloop[pid_loop1].pid[4],pidloop[pid_loop1].pid[5],
			                          pidloop[pid_loop1].pid[6],pidloop[pid_loop1].pid[7],
			                          pidloop[pid_loop1].pid[8],&e_myl, &e_myl_1[zfxt_xh], &ud_myl_1[zfxt_xh]);
						
						    aopoint[nao[5]].av=aopoint[nao[5]].av+du_pr;
				            aopoint[nao[5]].av=max(aopoint[nao[5]].av,0.5*ai_run_l[nfw[5]]);
                            aopoint[nao[5]].av=min(aopoint[nao[5]].av,ai_run_h[nfw[5]]);
					    }
					}
				}
			}
		}
		else{//乏气送粉：乏气倒温风
			if(0==stop_pfj_1[zfxt_xh] && 1==stop_pfj)msf_loop_mod[zfxt_xh]=2; 
			if(2==msf_loop_mod_1[zfxt_xh] && 0==msf_loop_mod[zfxt_xh])mgm_loop_mod[zfxt_xh]=0;
		}
	}

	//启制粉
    scfm_state=0; hhfm_state=0; gmjckm_state=0; //三次风门、混合风门、给煤机出口门状态，1—开，-1—关，0—不定
	if(1==mgm_loop_mod[zfxt_xh]){
		//磨出口温度高，退出一键启，报警
		if(mwd_his[zfxt_xh][0]>mwd_cut_h[zfxt_xh] && cont_mmj_run[zfxt_xh]<1){
			mgm_loop_mod[zfxt_xh]=0;
            for(i=0;i<10;i++)sd[i]=manu_flag;
		    loop[iloop].wCutWarn=42;
		}

		//启排前初始化
		//开三次热风门，关三次冷风门
		for(i=0;i<scfm_num;i++){
			//开三次热风门:
			j=ids[ids_xh].PointID[8];
			if(type_ao==ids[ids_xh].PointType[8]  && j>=0 && (j+i)<ao_num){//AO点：#1门、#2门
				kkk++;
				k=j+i;
				l=aopoint[k].nAIID; if(l<0 || l>=ai_num){loop[iloop].wCutWarn=108;loop_call[iloop]=0;return;}
				aa=0.1*(aipoint[l].fLimitHigh-aipoint[l].fLimitLow);
				aopoint[k].av=ai_run_h[l];
				if(aipoint[l].av>(min(aopoint[k].fLimitHigh,ai_run_h[l])-aa)){jjj++;scfm_state=scfm_state+1;}
			}
			else if(type_do==ids[ids_xh].PointType[8]  && j>=0 && (j+2*i)<do_num){//DO点：#1门开、#1门关、 #2门开、#2门关
				kkk++;
				k=2*i+j; 
				l=dopoint[k].nDIID; if(l<0 || l>=di_num){loop[iloop].wCutWarn=108;loop_call[iloop]=0;return;}
				if(0==dipoint[l].dv){SetDO(k,1); SetDO((k+1),0);}
				else {jjj++;scfm_state=scfm_state+1;}
			}
                
			//关三次冷风门
			j=ids[ids_xh].PointID[9];
			if(type_ao==ids[ids_xh].PointType[9]  && j>=0 && (j+i)<ao_num){
				kkk++;
				k=j+i;
				l=aopoint[k].nAIID; if(l<0 || l>=ai_num){loop[iloop].wCutWarn=109;loop_call[iloop]=0;return;}
				aa=0.1*(aipoint[l].fLimitHigh-aipoint[l].fLimitLow);
				aopoint[k].av=0.0;
				if(aipoint[l].av<(max(aopoint[k].fLimitLow,ai_run_l[l])+aa)){jjj++;scfm_state=scfm_state+1;}
			}
			else if(type_do==ids[ids_xh].PointType[9]  && j>=0 && (j+2*i)<do_num){//DO点：#1门开、#1门关、 #2门开、#2门关
				kkk++;
				k=2*i+j; 
				l=dopoint[k].nDIID; if(l<0 || l>=di_num){loop[iloop].wCutWarn=109;loop_call[iloop]=0;return;}
				if(1==dipoint[l].dv){SetDO(k,0); SetDO((k+1),1);}
				else {jjj++;scfm_state=scfm_state+1;}
			}
		}
		if(scfm_state==(2*scfm_num))scfm_state=1;
		else                        scfm_state=0;

		//开吸潮管，不作为启磨的必要条件，2019-11-09
		for(i=0;i<2;i++){
			j=ids[ids_xh].PointID[10];
			if(type_ao==ids[ids_xh].PointType[10] && j>=0 && j<ao_num)aopoint[k].av=95.0;
			else if(type_do==ids[ids_xh].PointType[10]  && j>=0 && (j+2*i)<do_num){//DO点：#1门开、#1门关、 #2门开、#2门关
				k=2*i+j; 
				SetDO(k,1); SetDO((k+1),0);
			}
		}			
            
		//开给煤机出口门
		i=0;
		j=ids[ids_xh].PointID[15];
		if(type_ao==ids[ids_xh].PointType[15] && j>=0 && j<ao_num){
			kkk++;
			k=j+i;
		    l=aopoint[k].nAIID;  if(l<0 || l>=ai_num){loop[iloop].wCutWarn=115;loop_call[iloop]=0;return;}
		    aa=0.1*(aipoint[l].fLimitHigh-aipoint[l].fLimitLow);
		    aopoint[k].av=ai_run_h[l];
		    if(aipoint[l].av>(min(aopoint[k].fLimitHigh,ai_run_h[l])-aa)){jjj++;gmjckm_state=gmjckm_state+1;}
		}
		else if(type_do==ids[ids_xh].PointType[15]  && j>=0 && (j+2*i)<do_num){//DO点：#1门开、#1门关、 #2门开、#2门关
			kkk++;
			k=2*i+j; 
			l=dopoint[k].nDIID; if(l<0 || l>=di_num){loop[iloop].wCutWarn=115;loop_call[iloop]=0;return;}
			if(0==dipoint[l].dv){SetDO(k,1); SetDO((k+1),0);}
			else {jjj++;gmjckm_state=gmjckm_state+1;}
		}
		else gmjckm_state=1;
		
		if(0==pfj_run[zfxt_xh]){
		    //关温风门0
			if(auto_flag==sd[0]){//独立温风门
				kkk++;
			    aa=0.1*(aipoint[nfw[0]].fLimitHigh-aipoint[nfw[0]].fLimitLow);
				aopoint[nao[0]].av=0.0;
				if(aipoint[nfw[0]].av<(max(aopoint[nao[0]].fLimitLow,0.0)+aa))jjj++;
			}
		    
			//关热1、冷2、给煤4、排入5、排变频6
			if(auto_flag==sd[4])aipoint[nfw[4]].av=aopoint[nao[4]].av;
			if(auto_flag==sd[6])aipoint[nfw[6]].av=aopoint[nao[6]].av;
			for(i=1;i<7;i++){ 
				if(auto_flag==sd[i] && i!=3){
					kkk++;
				    aa=0.1*(aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow);
					aopoint[nao[i]].av=0.0; 
					if(aipoint[nfw[i]].av<(max(aopoint[nao[i]].fLimitLow,0.0)+aa))jjj++;
				}
			}
		}
		
		//开磨入混合风门
		if(nao[7]>=0){
			kkk++;
			aa=0.1*(aipoint[nfw[7]].fLimitHigh-aipoint[nfw[7]].fLimitLow);
			aopoint[nao[7]].av=ai_run_h[nfw[7]];
			if(aipoint[nfw[5]].av>(min(aopoint[nao[7]].fLimitHigh,ai_run_h[nfw[7]])-aa)){jjj++;hhfm_state=hhfm_state+1;}
		}
		else if(ndo_hhfm[zfxt_xh]>=0){
			kkk++;
			k=ndo_hhfm[zfxt_xh];
			l=dopoint[k].nDIID;
			if(0==dipoint[l].dv){SetDO(k,1); SetDO((k+1),0);}
			else {jjj++;hhfm_state=hhfm_state+1;}
		}
		else hhfm_state=1;
			
		//启排粉机
		if(0==pfj_run[zfxt_xh]){
			if(kkk==jjj && jjj>0){
				if(ndo_lfj[0]>=0 && ndo_lfj[1]>=0 && 0==lfj_run){SetDO(ndo_lfj[0],1);SetDO(ndo_lfj[1],0);}//先启冷风机
			    if(1==lfj_run)                                  {SetDO(ndo_pfj[0],1);SetDO(ndo_pfj[1],0);}//后启排粉机
			}
		}
		else{//三次风门、混合风门、给煤机出口门未开，退出一键启磨过程
			if(scfm_state!=1 || hhfm_state!=1 || gmjckm_state!=1){
				mgm_loop_mod[zfxt_xh]=0;
				for(i=0;i<10;i++)sd[i]=manu_flag;
				loop[iloop].wCutWarn=2002;
			}
		}
		
		if(1==pfj_run[zfxt_xh]){
			if(zhifxt_type>0){//热风送粉
				if(0==bpq_run && 1==lfj_run){SetDO(ndo_bpq[0],1);SetDO(ndo_bpq[1],0);}//启变频器
				if(1==bpq_run){
					aa=aopoint[nao[6]].fLimitHigh-aopoint[nao[6]].fLimitLow;
					aopoint[nao[6]].av=max((0.3*aa),aopoint[nao[6]].av);
					if(aipoint[nfw[6]].av>(0.2*aa)){k=1;ai_run_h[nfw[5]]=97.0;}//变频器已运行，放开排入门上限
					else                            k=0;                       //变频器未运行，不可以开排入口门
				}
				else           k=1;
				if(1==bp_to_gp)k=1;//变频未启动，直接转工频
				if(auto_flag==sd[5] && aopoint[nao[5]].av<ai_run_h[nfw[5]] && 1==k){//开排入门
					if(1==bpq_run)                      aopoint[nao[5]].av=aopoint[nao[5]].av+1.0;//变频器已运行，快开排入门
					else{
						if(     aopoint[nao[5]].av<1.50)aopoint[nao[5]].av=1.5;                   
						else if(aopoint[nao[5]].av<3.00)aopoint[nao[5]].av=aopoint[nao[5]].av+0.1;//躲过排粉机启动时的浪涌电流
					    else if(aopoint[nao[5]].av<10.0)aopoint[nao[5]].av=aopoint[nao[5]].av+0.2;
				    	else if(aopoint[nao[5]].av<20.0)aopoint[nao[5]].av=aopoint[nao[5]].av+0.25;
					    else if(aopoint[nao[5]].av<30.0)aopoint[nao[5]].av=aopoint[nao[5]].av+0.3;
				    	else if(aopoint[nao[5]].av<40.0)aopoint[nao[5]].av=aopoint[nao[5]].av+0.4;
					    else if(aopoint[nao[5]].av<50.0)aopoint[nao[5]].av=aopoint[nao[5]].av+0.5;
					    else if(aopoint[nao[5]].av<60.0)aopoint[nao[5]].av=aopoint[nao[5]].av+1.0;
					    else if(aopoint[nao[5]].av<70.0)aopoint[nao[5]].av=aopoint[nao[5]].av+1.5;
					    else if(aopoint[nao[5]].av<80.0)aopoint[nao[5]].av=aopoint[nao[5]].av+2.0;
					    else                            aopoint[nao[5]].av=aopoint[nao[5]].av+2.5;
					}
				}
                
				if(1==bpq_run && auto_flag==sd[6] && aopoint[nao[5]].av>(ai_run_h[nfw[5]]-fmsc[5])){//变频运行且排入门已全开，加变频
					aa=aipoint[nfw[6]].fLimitHigh-aipoint[nfw[6]].fLimitLow;
					if(     aopoint[nao[6]].av<(0.5*aa))aopoint[nao[6]].av=aopoint[nao[6]].av+0.003*aa;
					else if(aopoint[nao[6]].av<(0.7*aa))aopoint[nao[6]].av=aopoint[nao[6]].av+0.005*aa;
					else                                aopoint[nao[6]].av=aopoint[nao[6]].av+0.010*aa;
				}

				k=0;
				if(1==bpq_run && auto_flag==sd[6]){
				    bb=0.03*(aipoint[nfw[6]].fLimitHigh-aipoint[nfw[6]].fLimitLow);
					aa=xz[xz_xh].xz[24]*ai_run_h[nfw[6]];
				    if(aopoint[nao[6]].av>(min(aopoint[nao[6]].fLimitHigh,aa)-bb))k++;
					if(aopoint[nao[6]].av>aa)aopoint[nao[6]].av=aa;
				}
				else if(auto_flag==sd[5]){
				    bb=0.03*(aipoint[nfw[5]].fLimitHigh-aipoint[nfw[5]].fLimitLow);
					aa=min(1.0,xz[xz_xh].xz[24])*ai_run_h[nfw[5]];
				    if(aopoint[nao[5]].av>(min(aopoint[nao[5]].fLimitHigh,aa)-bb))k++;
					if(aopoint[nao[5]].av>aa)aopoint[nao[5]].av=aa;
				}
				if(0==k)cont_msf_zt0[zfxt_xh]=(short)max(cont_msf_zt0[zfxt_xh],90);//启磨前开排入风门过程中，磨送风压力暂态
			}
			else{//乏气送粉
				if(0==mgm_loop_mod_1[zfxt_xh])msf_loop_mod[zfxt_xh]=1;//温风倒乏气
			    if(1==msf_loop_mod[zfxt_xh])cont_msf_zt0[zfxt_xh]=(short)max(cont_msf_zt0[zfxt_xh],90);//启磨温倒乏过程中，磨送风压力暂态
				if(0==msf_loop_mod[zfxt_xh] && wfdfq_over[zfxt_xh]>0)k=1;
				else                                                 k=0;
			}

			//排粉机正常、磨温度合格、排入口温度合格，启磨煤机
			if(k>0 && mwd_his[zfxt_xh][0]>(mwd_cut_l[zfxt_xh]-5) && mwd_his[zfxt_xh][0]<mwd_cut_h[zfxt_xh] && aipoint[nai_prkwd[zfxt_xh]].av>aipoint[nai_prkwd[zfxt_xh]].fCutLow){
				//启动高压油泵
				if(ndo_gyyb[0]>=0 && 0==gyyb_run[zfxt_xh]){//启高压油泵
				    for(i=0;i<2;i++){SetDO(ndo_gyyb[2*i],1); SetDO(ndo_gyyb[2*i+1],0);}
				}
				//启动磨煤机
				if(gyyb_run[zfxt_xh]>30 && mwd_his[zfxt_xh][0]>mwd_cut_l[zfxt_xh]){SetDO(ndo_mmj[0],1); SetDO(ndo_mmj[1],0);}
			}
		}
			
//		if(cont_mmj_run[zfxt_xh]>20){//磨煤机已运行,躲过启动瞬间的磨煤机断销危险,扬子刘春林提出。但川维#5炉超温2019-06-15
		if(cont_mmj_run[zfxt_xh]>0){//磨煤机已运行,立即加煤，防止超温。
			if(0==cont_gmj_run[zfxt_xh]){
				SetDO(ndo_gmj[0],1); SetDO(ndo_gmj[1],0);//启给煤机
				aopoint[nao[4]].av=max(aopoint[nao[4]].fLimitLow,xz[xz_xh].xz[23]);//加初始转速,为启动变频器做准备
			}
			if(cont_gmj_run[zfxt_xh]>0){//加煤，进入自寻优，退出模式
				i_opu_limit_time[zfxt_xh]=(short)(1.5*fz0_time);
		        if(1==optimal_area)cont_self_opt[zfxt_xh]=zhfxt_his_time;//优化区，一键启磨后直接进入自寻优
				cont_self_opt_delay[zfxt_xh]=0;
				if(1==optimal_area)cont0[zfxt_xh]=fz0_time;
			    aopoint[nao[4]].av=ai_run_h[nfw[4]];
				sd[4]=auto_flag;
			    mgm_loop_mod[zfxt_xh]=0;
			}
		}
		else{//磨煤机未运行
			if(cont_gmj_run[zfxt_xh]>0){
				SetDO(ndo_gmj[0],0);
				SetDO(ndo_gmj[1],1);
				aopoint[nao[4]].av=0.0;
			}
		}
	}
	    
	if(2==mgm_loop_mod_1[zfxt_xh] && 0==mgm_loop_mod[zfxt_xh]){
		for(i=0;i<10;i++)sd[i]=manu_flag;
		cont_close_rfm_when_stop[zfxt_xh]=0;
	}
	if(1==mgm_loop_mod_1[zfxt_xh] && 0==mgm_loop_mod[zfxt_xh])sd[7]=manu_flag;
	

	if(0==cont_mmj_run[zfxt_xh]){
		if(ndi_allow_stop_mmj1>=0)dipoint[ndi_allow_stop_mmj1].dv=0;
		if(ndi_allow_stop_mmj2>=0)dipoint[ndi_allow_stop_mmj2].dv=0;
	}
	if(cont_stop_gmj[zfxt_xh]>=10000)cont_stop_gmj[zfxt_xh]=10000;
   	
	
	if(0!=cont_self_opt_1[zfxt_xh] && 0==cont_self_opt[zfxt_xh] && auto_flag==sd[4])cont_self_opt_delay[zfxt_xh]=(short)max(fz0_time,2*Ti0);//寻优结束，延时赋值
    if(0==cont_self_opt_1[zfxt_xh] && 0!=cont_self_opt[zfxt_xh])cont_self_opt_delay[zfxt_xh]=0;//寻优开始，延时清零

	//自寻优送OPU显示
	j=ids[ids_xh].PointID[19];
	if(manu_flag==sd[4])            aipoint[j].av=0.0;
	else{
		if(cont_self_opt[zfxt_xh]>0)aipoint[j].av=cont_self_opt[zfxt_xh];//正在寻优
		else{
			if(1==optimal_area)     aipoint[j].av=1.0;                   //优化区
			else                    aipoint[j].av=-1.0;                  //非优区
		}
	}
	aipoint[j].nRet=0;
	
	//一键起停模式送DPU1：>1,启制粉；<-1停制粉，引风进入暂态；DPU2：>2且变化，开热三和吸潮，关冷三；<-15且变化，关热三和吸潮，开冷三。
	j=ids[ids_xh].PointID[17];
	if(type_ai==ids[ids_xh].PointType[17] && j>=0 && j<ai_num){
	    aipoint[j].nRet=0;
        aipoint[j].av=min(aipoint[j].av,30);
        aipoint[j].av=max(aipoint[j].av,-30);

		if(     aipoint[j].av>  1.0)aipoint[j].av=aipoint[j].av-1.0;
		else if(aipoint[j].av< -1.0)aipoint[j].av=aipoint[j].av+1.0;
		else if(aipoint[j].av> 0.01)aipoint[j].av=aipoint[j].av-0.01;
		else if(aipoint[j].av<-0.01)aipoint[j].av=aipoint[j].av+0.01;
		else                        aipoint[j].av=0.0;
        
		if(1==mgm_loop_mod[zfxt_xh] && aipoint[j].av< 2)aipoint[j].av= 10;//启制粉中
		if(2==mgm_loop_mod[zfxt_xh] && aipoint[j].av>-2)aipoint[j].av=-10;//停制粉中
		if(2==mgm_loop_mod_1[zfxt_xh] && 0==mgm_loop_mod[zfxt_xh]){//停制粉完成
			if(0==pfj_run[zfxt_xh])aipoint[j].av=min(aipoint[j].av,-30.0);
			else                   aipoint[j].av=0;
		}
	}
	
	//启停制粉系统计时送opu显示
	switch(mgm_loop_mod[zfxt_xh]){
		case -1: aipoint[nai_stop_mmj].av=0.0;
				 break;
		case 0:  aipoint[nai_stop_mmj].av=0.0;
				 break;
		case 1:  if(0==mgm_loop_mod_1[zfxt_xh])aipoint[nai_stop_mmj].av=0.0;
				 if(0==pfj_run[zfxt_xh]){
					 if(jjj<1)aipoint[nai_stop_mmj].av=kkk;
				     else     aipoint[nai_stop_mmj].av=jjj;
				 }
				 if(1==pfj_run[zfxt_xh]){
					 if(0==pfj_run_1[zfxt_xh])aipoint[nai_stop_mmj].av=0.0;
				     if(cont_gmj_run[zfxt_xh]<1)aipoint[nai_stop_mmj].av=aipoint[nai_stop_mmj].av+1.0;
				 }
				 break;
		case 2:  
			     if(cont_gmj_run[zfxt_xh]>0)aipoint[nai_stop_mmj].av=cont_stop_gmj[zfxt_xh];
				 else{
					 if(cont_mmj_run[zfxt_xh]>0){
						 if(cont_stop_gmj[zfxt_xh]<180 || (ndi_allow_stop_mmj1>=0 && cont_stop_gmj[zfxt_xh]<(short)xz[xz_xh].xz[17])){
							  aipoint[nai_stop_mmj].av=cont_stop_gmj[zfxt_xh];//计时准备停磨
						 }
					     else aipoint[nai_stop_mmj].av=-de0_fz;          //计时到，显示电流变化率
					 }
					 else{
						 if(0==stop_pfj)aipoint[nai_stop_mmj].av=cont_stop_gmj[zfxt_xh];
						 else{
							 aipoint[nai_stop_mmj].av=cont_stop_gmj[zfxt_xh];//计时，弹出停排对话，准备关再循环门
							 if(cont_stop_pfj[zfxt_xh]>0)aipoint[nai_stop_mmj].av=cont_stop_pfj[zfxt_xh];//计时准备停排
						 }
					 }
				 }
			     break;
		default: break;
	}
	
	if(cont_open_zxhm[zfxt_xh]<3595 && cont_open_zxhm[zfxt_xh]>0){
		if(mgm_loop_mod[zfxt_xh]>0 || msf_loop_mod[zfxt_xh]>0 || cont_mmj_run[zfxt_xh]>0 || pfj_run[zfxt_xh]>0 || aopoint[nao[3]].av<5.0){
			cont_open_zxhm[zfxt_xh]=0;
		    cont_open_zxhm_1[zfxt_xh]=0;
		}
	}
	if(cont_open_zxhm[zfxt_xh]>0 && mwd_state[zfxt_xh]<-1){aopoint[nao[3]].av=0.0; cont_open_zxhm[zfxt_xh]=0; cont_open_zxhm_1[zfxt_xh]=0;}
    if(cont_open_zxhm_1[zfxt_xh]>0 && 0==cont_open_zxhm[zfxt_xh])aopoint[nao[3]].av=0.0;

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环	
		for(i=0;i<2;i++){for(j=0;j<10;j++) ProcessValue[i][j]=0.0;}
		ProcessValue[1][0]=e1;
		ProcessValue[0][0]=e0;

		ProcessValue[1][1]=de1_fz;            
		ProcessValue[0][1]=de0_fz;

		ProcessValue[1][2]=cont1[zfxt_xh]+cont_prkm[zfxt_xh]+cont_gm_prwd[zfxt_xh]+cont_pdks[zfxt_xh]+cont_open_zxhm[zfxt_xh];
		ProcessValue[1][3]=det_gmjao;
		if(0==optimal_area)ProcessValue[1][4]=mdl_aver_his[zfxt_xh][0]-mdl_aver_his[zfxt_xh][y0_aver_time];
		else               ProcessValue[1][4]=det_mdl;
		ProcessValue[1][5]=cont_wdyl_low[zfxt_xh];
		ProcessValue[1][6]=cfyl_state[zfxt_xh];
		ProcessValue[1][7]=i_opu_limit_time[zfxt_xh]+cont_wfm_ctrol[zfxt_xh];
		ProcessValue[1][8]=cont_self_opt[zfxt_xh]+cont_close_rfm_when_stop[zfxt_xh];
		if(cont_self_opt[zfxt_xh]>0)ProcessValue[1][9]=imdl_max;
		else                        ProcessValue[1][9]=cont_sp0[zfxt_xh];//非优区运行时，调整磨电流给定值周期

		ProcessValue[0][2]=cont0[zfxt_xh];
		ProcessValue[0][3]=du[4];
		ProcessValue[0][4]=du_pr;
		ProcessValue[0][5]=cont_mwd_low[zfxt_xh];
		ProcessValue[0][6]=cont_cfyl_low[zfxt_xh];
		if(cont_mmj_run[zfxt_xh]<9999)ProcessValue[0][7]=cont_mmj_run[zfxt_xh];           
		else                          ProcessValue[0][7]=fcont_mmj_run[zfxt_xh];    
		if(cont_self_opt[zfxt_xh]>0 || cont_stop_gmj[zfxt_xh]>0)ProcessValue[0][8]=mdl_max-mdl_aver_his[zfxt_xh][0]; 
		ProcessValue[0][9]=mdl_max;                   
		
		if(1==(short)xz[xz_xh].xz[29]){
		    ProcessValue[1][0]=cont_mmj_run[zfxt_xh];           
		    ProcessValue[0][0]=cont_mmj_run_1[zfxt_xh];     
			ProcessValue[1][2]=det_mdl;
		    ProcessValue[1][3]=cont_wfm_ctrol[zfxt_xh];
		    ProcessValue[1][4]=cont_mwd_low[zfxt_xh];
			ProcessValue[0][5]=mdl_aver_his[zfxt_xh][0]-mdl_aver_his[zfxt_xh][y0_aver_time];
			ProcessValue[0][6]=det_mwd;
		    ProcessValue[0][7]=stop_pfj;
		    ProcessValue[0][8]=cont_gmj_run[zfxt_xh];
		    ProcessValue[0][9]=cont_stop_gmj[zfxt_xh];
		    ProcessValue[1][9]=cont_close_rfm_when_stop[zfxt_xh];
		    ProcessValue[1][6]=0;

		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=mdl_aver_his[zfxt_xh][6*i];
		        ProcessValue[0][i]=gmj_ao_his[zfxt_xh][6*i];
			}
		}
		if(3==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=scfm_state;
			ProcessValue[1][1]=hhfm_state;
			ProcessValue[1][2]=gmjckm_state;
			ProcessValue[1][3]=0;  
			ProcessValue[1][4]=kkk;
			ProcessValue[0][4]=jjj;
			ProcessValue[1][5]=i_opu_limit_time[zfxt_xh];
			ProcessValue[1][6]=cont_self_opt_delay[zfxt_xh];
		    ProcessValue[1][7]=0;
		    ProcessValue[1][8]=cont_self_opt[zfxt_xh];
			ProcessValue[0][5]=optimal_area;
			ProcessValue[0][6]=SP[nsp_optimal_area];
			ProcessValue[0][7]=cont_mmj_run[zfxt_xh];           
		    ProcessValue[0][8]=mdl_max-mdl_aver_his[zfxt_xh][0]; 

		}
		if(4==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=mdl_his[zfxt_xh][3*i];
		        ProcessValue[0][i]=mdl_aver_his[zfxt_xh][3*i];
			}
		}
		if(5==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){
				for(j=0;j<10;j++)ProcessValue[i][j]=0.0;
				ProcessValue[i][0]=ndo_lfj[i];
				ProcessValue[i][1]=ndo_bpq[i];
				ProcessValue[i][2]=ndo_gmj[i];
				ProcessValue[i][3]=ndo_mmj[i];
				ProcessValue[i][4]=ndo_pfj[i];

				if(ndo_lfj[i]>=0)ProcessValue[i][5]=dopoint[ndo_lfj[i]].nDIID;
				if(ndo_bpq[i]>=0)ProcessValue[i][6]=dopoint[ndo_bpq[i]].nDIID;
				if(ndo_gmj[i]>=0)ProcessValue[i][7]=dopoint[ndo_gmj[i]].nDIID;
				if(ndo_mmj[i]>=0)ProcessValue[i][8]=dopoint[ndo_mmj[i]].nDIID;
				if(ndo_pfj[i]>=0)ProcessValue[i][9]=dopoint[ndo_pfj[i]].nDIID;
			}
            ProcessValue[1][5]=lfj_run;
            ProcessValue[1][6]=bpq_run;
            ProcessValue[1][7]=bp_to_gp;
            ProcessValue[1][9]=pfj_run[zfxt_xh];
		}
		if(6==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[0][j]=nao[j];
				ProcessValue[1][j]=sd[j];
			}
		}
		if(8==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=ao_top[i];
		        ProcessValue[0][i]=cfyl_his[zfxt_xh][3*i];
			}
		}
		if(9==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=ao_top[i];
		        ProcessValue[0][i]=cont_aoks[zfxt_xh][i];
			}
		}
		if(10==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=cont_prkm[zfxt_xh];
			ProcessValue[1][1]=cont_gm_prwd[zfxt_xh];
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){for(j=0;j<10;j++)ProcessValue[i][j]=0.0;}
			for(i=0;i<4;i++){
				ProcessValue[1][i]=ndo_gyyb[i];
			    if(ndo_gyyb[i]>=0)ProcessValue[0][i]=dopoint[ndo_gyyb[i]].nDIID;
			}
			ProcessValue[1][4]=gyyb_run[zfxt_xh];
			ProcessValue[0][4]=cont_mmj_stop[zfxt_xh];
			ProcessValue[0][5]=gmj_dmi[zfxt_xh];
		}
		if(12==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=prkmao_his[zfxt_xh][150+15*i];
				ProcessValue[0][i]=prkmao_his[zfxt_xh][15*i];
			}
			ProcessValue[1][9]=prkmao_his[zfxt_xh][299];
		}
		if(13==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=sd[i];
				ProcessValue[0][i]=nao[i];
			}
		}	
	}

	MOD[mod_xh]=mgm_loop_mod[zfxt_xh];

	for(i=zhfxt_his_time-1;i>0;i--){
        mdl_aver_his[zfxt_xh][i]=mdl_aver_his[zfxt_xh][i-1];
		gmj_ao_his[zfxt_xh][i]=gmj_ao_his[zfxt_xh][i-1];
		cfyl_his[zfxt_xh][i]=cfyl_his[zfxt_xh][i-1];
	}

    
	//计算磨电流时间均值
	aa=0.0;
	for(i=0;i<y0_aver_time;i++)aa=aa+mdl_his[zfxt_xh][i];
	mdl_aver_his[zfxt_xh][0]=aa/(float)y0_aver_time;
	//启磨初期，电流存储值中滤除瞬间电流剑锋值，为后续寻优作准备
	if(cont_mmj_run[zfxt_xh]<=qm_data_time){
		for(i=0;i<zhfxt_his_time;i++)mdl_his[zfxt_xh][i]=mdl_his[zfxt_xh][0];
	}
	if(cont_mmj_run[zfxt_xh]<=qm_data_time)mdl_aver_his[zfxt_xh][0]=0;
	aipoint[ny0].av=mdl_aver_his[zfxt_xh][0];

    if(cont_mmj_run_1[zfxt_xh]>0 && 0==cont_mmj_run[zfxt_xh])aopoint[nao[4]].av=0.0;//停磨瞬间，给煤机输出清零；

	//皮带卡瑟控制，2019-10-18，川维
	j=nai_gmjdl[zfxt_xh];
	if(j>=0){
	    if(1==sd[4] && 0==mgm_loop_mod[zfxt_xh] && 0==cont_pdks[zfxt_xh] && aipoint[j].av>aipoint[j].fRunHigh)cont_pdks[zfxt_xh]=7;
	}
	if(cont_pdks[zfxt_xh]>0){
		 aopoint[nao[4]].av=3.0*aipoint[nfw[4]].fRunHigh;
	     if(cont_pdks[zfxt_xh]==1){
			 aopoint[nao[4]].av=gmj_ao_his[zfxt_xh][0];
		     cont_pdks[zfxt_xh]=-60;
		 }
	}
	else gmj_ao_his[zfxt_xh][0]=aopoint[nao[4]].av;

	if(0==cont_mmj_run[zfxt_xh])msf_yd=0.0;//磨煤机停止，磨送风裕度清零，用于历史记录
	cfyl_his[zfxt_xh][0]=aipoint[ny1].av;//粗分压力

	//计算温、热、冷、再风门的手自动
	j=0;l=0;
	if(0==zhifxt_type)k=3; //乏气送粉，温热冷  投自动
	else              k=4; //热风送粉，温热冷再投自动
	for(i=0;i<k;i++){j=j+sd_1[zfxt_xh][i];l=l+sd[i];}
	if(j>l)for(i=0;i<k;i++)sd[i]=0;

	for(i=0;i<10;i++){
		if(nma[i]>=0){
			if(auto_flag==sd_1[zfxt_xh][i] && manu_flag==sd[i] && AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=0;//切手动，AO置非点动
			MA[nma[i]]=sd[i];
		}
		sd_1[zfxt_xh][i]=sd[i];
	}


	cont_self_opt_1[zfxt_xh]=cont_self_opt[zfxt_xh];
	cont_mmj_run_1[zfxt_xh]=cont_mmj_run[zfxt_xh];
	
	stop_pfj_1[zfxt_xh]=stop_pfj;
	pfj_run_1[zfxt_xh]=pfj_run[zfxt_xh];
	SP[nsp_optimal_area]=(float)optimal_area;
	msf_loop_mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
	mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
	cont_mwd_low_1[zfxt_xh]=cont_mwd_low[zfxt_xh];
	cont_cfyl_low_1[zfxt_xh]=cont_cfyl_low[zfxt_xh];
	if(cont_mwd_low[zfxt_xh]>0 || cont_cfyl_low[zfxt_xh]>0)cont_wdyl_low[zfxt_xh]++;
	else                                                   cont_wdyl_low[zfxt_xh]=0;
	do_mmj_1[zfxt_xh]=dopoint[ndo_mmj[0]].dv;
	cont_open_zxhm_1[zfxt_xh]=cont_open_zxhm[zfxt_xh];
	fw4_h_1[zfxt_xh]=ai_run_h[nfw[4]];
	sp0_1[zfxt_xh]=SP[nsp0];
	msf_loop_auto_1[zfxt_xh]=msf_loop_auto[zfxt_xh];


	//磨送风裕度送OPU显示
	j=ids[ids_xh].PointID[18];
	if(type_ai==ids[ids_xh].PointType[18] && j>=0 && j<ai_num){aipoint[j].av=msf_yd; aipoint[j].nRet=0;}
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}

