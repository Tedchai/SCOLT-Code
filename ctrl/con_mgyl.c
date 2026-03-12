/****************************** con_mgyl.c *******************************/
/* 本程序适用于：多台母管制锅炉负荷协调控制,最多可带10台炉；
 (1) 被控量—母管压力;
 (2) 控制量—各台锅炉的负荷给定输出，AO个数等于锅炉个数，序号按#1、#2、''' #10 连续排列，对应的阀位为各台锅炉负荷；
 (3) 控制模式:0，主汽流量，调节给粉机转速控制本炉负荷;                           0.00—0.75
              1，主汽压力，调节给粉机转速控制主汽压力;                           0.75—1.75
			  2，负荷协调主，调节给粉机转速控制来自于Pm_dcs的负荷给定。          1.75—2.75
			  3，负荷协调副，配合主调，调节给粉机转速控制来自于Pm_dcs的负荷给定。2.75—3.75
 (5) 各炉负荷分配系数alfa之和为1.0；
 (6) cont_zt1—偏差大，暂态过程控制；
 (7) 消振措施：单台炉负荷偏差过大，停止该炉调节；多台炉负荷偏差过大，全部停止调节；
 (8) 锅炉熄火/汽机打闸，调节能力不够时切手动。
 (9) DEH振荡，导致母管压力波动，统计20秒内母管压力震荡次数y_zdcs[2]，若大于2次切手动。
 (10)风系统负荷率syf_fh对AO的限制：>150，负荷给定不增；
（11）副调：control_n[i]>0,调节；<0:不调节；
*/
#include "proj.h"
void con_mgyl(const short iloop,const short nao_num)
{
	static float e0_1,ud_1,sp_1,fb0_1[2],fb1_1[2],wr_test_1[2],aoi_1[10],fw_run_h_1[10],fw_run_l_1[10],xz28_1,mgyl_cutlow_1,ai_mod_his[10][300];
	static float y_his[fw_his_time],y_aver_his[fw_his_time],dq_all_auto_his[fw_his_time],pz_his[10][fw_his_time];
	static float dqi_his[10][fw_his_time],n_his[10][fw_his_time],n_aver_his[10][fw_his_time],ao_all_his[fw_his_time],ao_all_aver_his[fw_his_time];
	static short cont,cont_zt1,cont_zt2,cont_zn,cont_ma,cont_fwks[10],control_n[10];
	static short cont_wr0,cont_wr0_1,wr_gz_flag,cont_wr0_ys,cont_sp,cont_nr[10],cont_nr_1[10];
	static short zd_num_his[10],ctrl_mod_1[10],auto_cut_ma[10],fhxt_num_1,fw_erro_cont[10],y0_erro_cont;
	float  e0,du,fb0,fb1,dy,ddq,fbwr,aa,bb,cc,alfa[10],alfa_wr[10],n_lc[10],ao_all_auto,det_ao_all_max,aoi_hl_min,det_mod[10];
	float  det_dqi[10],det_pz[10];
	short  i,j,k,l,sd[10],zd_num,ctrl_mod[10],fhxt_num,zt_num,ft_num,gl_run[10],gl_run_num,n_max,n_min;
	short  pid_loop[10],controler0,xt_loop_auto,y_zdcs[2],zt1_time,gl_top[10],gl_top_num;  
	short  ny0,nsp,xz_xh,ids_xh,nao[10],nfw[10],nma[10],nao_all,fhtj_cycle,fw_hgh_cs[10],fw_low_cs[10],fwzd_cs[10],ao_all_h_cs,ao_all_l_cs,ao_all_hl_cs;

	short  AO_fbwr[10],AO_xtnum[10],DO_fhxt2[10];//在点表中分别按#1、#2、...、#10 炉的顺序连续排列
	short  AI_mod[10],DI_cp_gfj[10],AI_pz[10],AI_fhxl[10],AI_syj[10];//在点表中分别按#1、#2、...、#10 炉的顺序连续排列
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	for(i=0;i<10;i++){nao[i]=-1;nfw[i]=-1;nma[i]=-1;ctrl_mod[i]=0;alfa[i]=0.0;alfa_wr[i]=0.0;dqi_his[i][0]=0.0;n_his[i][0]=0.0;fw_hgh_cs[i]=0;fw_low_cs[i]=0;
	                  gl_top[i]=0;pid_loop[i]=-1;gl_run[i]=-1;sd[i]=0;det_dqi[i]=0.0;det_pz[i]=0.0;}

	//计算控制器
	for(i=0;i<pid_state_num;i++)pid_loop[i]=loop[iloop].npidloop[i];//0-主副调节、1-2炉协调、2-3炉协调、3-4-5炉协调、4-6炉以上
	for(i=1;i<10;i++) if(pid_loop[i]<0)pid_loop[i]=pid_loop[i-1];

	pid_loop[0]=loop[iloop].npidloop[0];    if(pid_loop[0]<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//无控制器
	if(nao_num>9 || nao_num<1 || nao_num>(do_num-2))         {loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//AO个数为零（防止内存溢出）
	nao[0]=loop[iloop].nao; 
	ny0=loop[iloop].ny0;            if(ny0<0   || ny0>=ai_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环被控量AI点序号
	nsp=aipoint[ny0].nSPPacketOffset; if(nsp<0 || nsp>=sp_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环设定值数组序号
	xz_xh=loop[iloop].nxz;      if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;};//校正参数数组序号
	ids_xh=loop[iloop].nids;    if(ids_xh<0 || ids_xh>=xz_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;};//辅助io数组序号

	zd_num=0;
	for(i=0;i<nao_num;i++){
        nao[i]=nao[0]+i;                        if(nao[i]<0 || nao[i]>=ao_num){loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//内环AO点序号
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		sd[i]=MA[nma[i]];
		if(auto_flag==sd[i])zd_num++;

		if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		else                       fw_erro_cont[i]=0;
		if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;
	}
		
	if(aipoint[ny0].nRet!=0)y0_erro_cont++;
	else                   y0_erro_cont=0;
	if(y0_erro_cont>100)   y0_erro_cont=100;


    for(i=0;i<nao_num;i++){
		AO_fbwr[i] =ids[ids_xh].PointID[0]+i; if(type_ao != ids[ids_xh].PointType[0]  || AO_fbwr[i]<0   || AO_fbwr[i]>=ao_num) {loop[iloop].wCutWarn=100;loop_call[iloop]=0;return;}//外扰前馈送#i锅炉AO点序号
	    AO_xtnum[i]=ids[ids_xh].PointID[1]+i; if(type_ao != ids[ids_xh].PointType[1]  || AO_xtnum[i]<0  || AO_xtnum[i]>=ao_num){loop[iloop].wCutWarn=101;loop_call[iloop]=0;return;}//协调个数送#i锅炉AO点序号
	    DO_fhxt2[i]=ids[ids_xh].PointID[2]+i; if(type_do != ids[ids_xh].PointType[2]  || DO_fhxt2[i]<0  || DO_fhxt2[i]>=do_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}//协调2标志点#i锅炉DO点序号
		AI_pz[i]   =ids[ids_xh].PointID[3]+i; if(type_ai != ids[ids_xh].PointType[3]  || AI_pz[i]<0     || AI_pz[i]   >=ai_num){loop[iloop].wCutWarn=103;loop_call[iloop]=0;return;}//#i锅炉主汽压力AI点序号
		AI_syj[i]  =ids[ids_xh].PointID[4]+i; if(type_ai != ids[ids_xh].PointType[4]  || AI_syj[i]<0    || AI_syj[i]  >=ai_num){loop[iloop].wCutWarn=104;loop_call[iloop]=0;return;}//#i锅炉送引风负荷率AI点序号
	    AI_mod[i]  =ids[ids_xh].PointID[5]+i; if(type_ai != ids[ids_xh].PointType[5]  || AI_mod[i]<0    || AI_mod[i]  >=di_num){loop[iloop].wCutWarn=105;loop_call[iloop]=0;return;}//#i锅炉MOD输入AI点序号
	    j          =ids[ids_xh].PointID[6]+i; if(type_ai != ids[ids_xh].PointType[6]  || j<0            ||           j>=ai_num){loop[iloop].wCutWarn=106;loop_call[iloop]=0;return;}//#i锅炉给粉转速n输入AI点序号
		n_his[i][0]=aipoint[j].av;
		n_lc[i]=aipoint[j].fLimitHigh-aipoint[j].fLimitLow;
	    DI_cp_gfj[i]=ids[ids_xh].PointID[7]+i;if(type_di != ids[ids_xh].PointType[7]  || DI_cp_gfj[i]<0 || DI_cp_gfj[i]>=di_num){loop[iloop].wCutWarn=107;loop_call[iloop]=0;return;}//#i锅炉压力高跳给粉机标志DI点序号
		AI_fhxl[i] =ids[ids_xh].PointID[17]+i;if(type_ai != ids[ids_xh].PointType[17] || AI_fhxl[i]<0   || AI_fhxl[i]  >=ai_num){loop[iloop].wCutWarn=117;loop_call[iloop]=0;return;}//#i锅炉主汽压力AI点序号
    }
	nao_all=ids[ids_xh].PointID[19];          if(type_ai != ids[ids_xh].PointType[19] || nao_all<0      || nao_all     >=ai_num){loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}//总负荷给定OPU显示AI点
	
	wr_dy_time=(short)max(1,xz[xz_xh].xz[3]);wr_dy_time=min(wr_dy_time,(fw_his_time-1));
   
	fhtj_cycle=(short)max(1,xz[xz_xh].xz[26]);


  	if(cont>0)	    cont--;
	if(cont_wr0>0)  cont_wr0--;
	if(cont_wr0<0)  cont_wr0++;
	if(wr_gz_flag>0)wr_gz_flag--;
	if(wr_gz_flag<0)wr_gz_flag++;
	if(cont_zt1>0)  cont_zt1--;
	if(cont_zt1<0)  cont_zt1++;
	if(cont_zt2>0)  cont_zt2--;
	if(cont_zt2<0)  cont_zt2++;
	if(cont_wr0_ys>0)cont_wr0_ys--;
	if(cont_wr0_ys<0)cont_wr0_ys++;
	if(cont_ma>0)     cont_ma--;
	if(cont_sp>0)     cont_sp--;
	if(cont_sp<0)     cont_sp++;
	if(cont_zn>0)     cont_zn--;
	if(cont_zn<0)     cont_zn++;

	for(i=0;i<10;i++){
		if(auto_cut_ma[i]>0)auto_cut_ma[i]--; //指示i炉给粉切手动
		if(auto_cut_ma[i]<0)auto_cut_ma[i]++; 
		if(control_n[i]>0)control_n[i]--;     //指示i炉给粉调节
		if(control_n[i]<0)control_n[i]++;
		if(cont_nr[i]>0)  cont_nr[i]--;       //i炉发生增负荷内扰
		if(cont_nr[i]<0)  cont_nr[i]++;       //i炉发生减负荷内扰
	}

	//内环补偿
	fb0=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(fabs(fb0_1[i])<0.0001 && fabs(aipoint[j].av)>0.001)fb0_1[i]=aipoint[j].av;//初次加入前馈，无扰
		    aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb0=fb0+aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
	}
	//外环补偿1:汽机计负荷
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(fabs(fb1_1[i])<0.0001 && fabs(aipoint[j].av)>0.001)fb1_1[i]=aipoint[j].av;//初次加入前馈，无扰
		    aa=aipoint[j].av-fb1_1[i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb1=fb1+aa*looppara[iloop].fb1[i];
		    fb1_1[i]=aipoint[j].av;
		}
	    else fb1_1[i]=0.0;
	}

	//计算各炉控制模式
	fhxt_num=0;
	for(i=0;i<nao_num;i++){
		ctrl_mod[i]=0;
		if(     aipoint[AI_mod[i]].av<0.75)ctrl_mod[i]=0;
		else if(aipoint[AI_mod[i]].av<1.75)ctrl_mod[i]=1;
		else if(aipoint[AI_mod[i]].av<2.75)ctrl_mod[i]=2;
		else if(aipoint[AI_mod[i]].av<3.75)ctrl_mod[i]=3;
		else                               ctrl_mod[i]=4;
		if(ctrl_mod[i]>0)fhxt_num++;
	}

	//计算母管压力=主汽压力
	//母管压力选择主汽压力时的修正量错，切手动、报警、退出，20190920
	if(aipoint[ny0].fCutLow>0.00001 || aipoint[ny0].fCutLow<-2.0){
		for(i=0;i<nao_num;i++){
			if(ctrl_mod[i]>=2){
				aopoint[AO_fbwr[i]].av=180.0;
				MA[nma[i]]=manu_flag;
			}
		}
		loop[iloop].wCutWarn=39; 
        loop_call[iloop]=0;
		return;
	}
    aa=0.0;k=0;
	for(i=0;i<nao_num;i++){
		if(aipoint[AI_pz[i]].av>(0.5*ai_run_l[AI_pz[i]]) && 0==aipoint[AI_pz[i]].nRet && aipoint[nfw[i]].av>(0.5*ai_run_l[nfw[i]])){
			aa=aa+aipoint[AI_pz[i]].av;
			k++;
		}
	}
	if(k>=2)aa=aa/(float)k;
	if(k>=2 && (1==(short)xz[xz_xh].xz[28] || 2==(short)xz[xz_xh].xz[28]))aipoint[ny0].av=aa+aipoint[ny0].fCutLow;//选择主汽压力替代母管压力时，修正
	if(fhxt_num<2 && (2==(short)xz[xz_xh].xz[28] || 3==(short)xz[xz_xh].xz[28]))SP[nsp]=aipoint[ny0].av;

	//各炉负荷、母管压力、母管压力时间均值等的历史记录初值
	for(i=0;i<nao_num;i++){dqi_his[i][0]=aipoint[nfw[i]].av; pz_his[i][0]=aipoint[AI_pz[i]].av;}
	y_his[0]=aipoint[ny0].av;
	aa=0.0;j=min(120,fw_his_time);
	for(i=0;i<j;i++)aa=aa+y_his[i];
	aa=aa/(float)j;
    y_aver_his[0]=aa;//母管压力时间均值
	j=ids[ids_xh].PointID[16];
	if(type_ai == ids[ids_xh].PointType[16] && j>=0 && j<ai_num){aipoint[j].av=aa;aipoint[j].nRet=0;}

	e0=SP[nsp]-aipoint[ny0].av;//偏差

	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(i=0;i<10;i++){for(j=0;j<300;j++)ai_mod_his[i][j]=0.01*j;}
	    e0_1=e0;
		ud_1=0.0;
		sp_1=SP[nsp];
		cont=0;
	    cont_wr0=0;
	    cont_zt1=0;
        cont_wr0_ys=3*wr_dy_time;
		cont_ma=60;
	    cont_wr0_1=cont_wr0;
	    wr_gz_flag=0;
		fhxt_num_1=fhxt_num;

	    aipoint[nao_all].av=0.0;
		for(i=0;i<nao_num;i++){
			if(1==getfirstcall_con())aopoint[nao[i]].av=aipoint[nfw[i]].av;//2019-10-02
		    aipoint[nao_all].av=aipoint[nao_all].av+aopoint[nao[i]].av;
			auto_cut_ma[i]=0;
			aopoint[AO_fbwr[i]].av=0.0;//外扰前馈
			ctrl_mod_1[i]=ctrl_mod[i];
			fw_run_h_1[i]=ai_run_h[nfw[i]];
			fw_run_l_1[i]=ai_run_l[nfw[i]];
		    aoi_1[i]=aopoint[nao[i]].av;

			for(j=0;j<fw_his_time;j++){
				dqi_his[i][j]=dqi_his[i][0];
				n_his[i][j]=n_his[i][0];
				n_aver_his[i][j]=n_his[i][0];
			    pz_his[i][j]=pz_his[i][0];
			}
		}
	    aipoint[nao_all].nRet=0;

		for(j=0;j<fw_his_time;j++){
			y_his[j]=y_his[0];
		    y_aver_his[j]=y_his[0];
			ao_all_his[j]=aipoint[nao_all].av;
			ao_all_aver_his[j]=aipoint[nao_all].av;
		}

		for(i=0;i<10;i++){
			cont_fwks[i]=0;
			control_n[i]=0;
	        zd_num_his[i]=zd_num;
			ctrl_mod_1[i]=ctrl_mod[i];
			cont_nr[i]=0;
			cont_nr_1[i]=cont_nr[i];
		}

		y0_erro_cont=0;
		cont_zn=0;
		cont_zt2=0;
		cont_sp=0;
		for(i=0;i<2;i++)wr_test_1[i]=0.0;
    	con_mgyl_call=5;
		xz28_1=xz[xz_xh].xz[28];
		mgyl_cutlow_1=aipoint[ny0].fCutLow;
		return;
	}
	
	//母管压力选点切换时无扰跟踪，2019-09-05
	if(fabs(xz28_1-xz[xz_xh].xz[28])>0.0001 || fabs(mgyl_cutlow_1-aipoint[ny0].fCutLow)>0.0001){
		first_call_con=2;
		SP[nsp]=aipoint[ny0].av;
	}

	//计算负荷运行上、下限
	aa=max(1.0,xz[xz_xh].xz[24]);aa=min(1.5,aa);
	for(i=0;i<nao_num;i++){
        //自动时限制调节幅度	
		if(auto_flag==sd[i]){
			ai_run_l[nfw[i]]=max(ai_run_l[nfw[i]],(fw_run_l_1[i]-10.0));
		    ai_run_l[nfw[i]]=min(ai_run_l[nfw[i]],(fw_run_l_1[i]+10.0));
			ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(fw_run_h_1[i]-10.0));
		    ai_run_h[nfw[i]]=min(ai_run_h[nfw[i]],(fw_run_h_1[i]+10.0));
		}
		ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],aa*ai_run_l[nfw[i]]); //负荷下限保安全，上限有可调节余量
	}
	
	//#i锅炉的MOD信号故障：调压报警，协调退出并指令给粉机切手动
	for(i=0;i<nao_num;i++){
		aa=-10000.0;bb=10000.0;
	    for(j=0;j<180;j++){
			aa=max(aa,ai_mod_his[i][j]);
		    bb=min(bb,ai_mod_his[i][j]);
		}
		det_mod[i]=aa-bb;
	    if((det_mod[i]<0.1 || aipoint[AI_mod[i]].nRet!=0) && ctrl_mod[i]>0){
            if(ctrl_mod[i]>1)auto_cut_ma[i]=10;
			ctrl_mod[i]=0;
            sd[i]=manu_flag;    
			loop[iloop].wCutWarn=27;
		}
	}
	
	//计算运行锅炉个数
	gl_run_num=0; 
	for(i=0;i<nao_num;i++){
		if(aipoint[nfw[i]].av>(0.5*ai_run_l[nfw[i]]) && aipoint[AI_pz[i]].av>(0.5*ai_run_l[AI_pz[i]]))gl_run[i]=1;
		else                                                                                          gl_run[i]=0;
		if(1==gl_run[i])gl_run_num++;
		if(0==gl_run[i])ctrl_mod[i]=0;
	}

	//计算调压锅炉个数
	fhxt_num=0;
	for(i=0;i<nao_num;i++) if(ctrl_mod[i]>0)fhxt_num++;
	
	//计算各炉控制模式：母管中有2炉及以上调压，调压炉进入协调
	if(fhxt_num>1){
		for(i=0;i<nao_num;i++) if(ctrl_mod[i]>0)ctrl_mod[i]=(short)max(2.01,ctrl_mod[i]);
	}
	else{
		for(i=0;i<nao_num;i++) ctrl_mod[i]=(short)min(1.01,ctrl_mod[i]);
	}
	
	//计算母管中主、副调节个数
	zt_num=0;ft_num=0;
	for(i=0;i<nao_num;i++){
		if(2==ctrl_mod[i])zt_num++;
		if(3==ctrl_mod[i])ft_num++;
	}

	if(2==gl_run_num && 1==zt_num && 1==ft_num)controler0=0;//主副调节
	else                                       controler0=2;//协调控制
	zt1_time=(short)min(8*fhtj_cycle,pidloop[pid_loop[controler0]].pid[1]);
	if(cont_zt2!=0)controler0=controler0+1;//暂态快速控制

	//计算锅炉效率
    for(i=0;i<nao_num;i++){
        bb=ai_run_h[nfw[i]]-ai_run_l[nfw[i]];
		if(bb>0.1)aipoint[AI_fhxl[i]].av=100*(aopoint[nao[i]].av-ai_run_l[nfw[i]])/bb;
		else      aipoint[AI_fhxl[i]].av=0.0;
        aipoint[AI_fhxl[i]].av=max(0.0,aipoint[AI_fhxl[i]].av);
		aipoint[AI_fhxl[i]].nRet=0;
	}

    //统计母管压力震荡次数
	y_zdcs[0]=0;y_zdcs[1]=0;j=min(120,(fw_his_time-1));k=0;
	aa=xz[xz_xh].xz[8];
	for(i=j;i>0;i--){
		if(k!= 1 && y_his[i]<(y_aver_his[i]+aa) && y_his[i-1]>(y_aver_his[i-1]+aa)){k= 1;y_zdcs[1]++;}
		if(k!=-1 && y_his[i]>(y_aver_his[i]-aa) && y_his[i-1]<(y_aver_his[i-1]-aa)){k=-1;y_zdcs[0]++;}
	}

	//投入母管协调个数增加、超过2个，调压锅炉全部投入自动；反之，全部切手动。
	if(fhxt_num_1<2 && fhxt_num>=2){
        cont_wr0_ys=2*wr_dy_time;
		for(i=0;i<nao_num;i++) if(ctrl_mod[i]>1)sd[i]=auto_flag;
	}
	if(fhxt_num_1>=2 && fhxt_num<2){
		for(i=0;i<nao_num;i++){
			if(gl_run_num>=3){
				sd[i]=manu_flag;
			    auto_cut_ma[i]=10; 
			}
		}
		if(0==loop[iloop].wCutWarn){
			if(gl_run_num>=3)loop[iloop].wCutWarn=28;//母管上运行锅炉3个以上，所有锅炉给粉机全切手动报警
			else             loop[iloop].wCutWarn=29;//母管上运行锅炉2个，所有锅炉报警
		}
	}

	//计算控制回路MA
	zd_num=0;
    for(i=0;i<nao_num;i++){ //计算各台锅炉协调控制程控切手动
		if(0==ctrl_mod_1[i] && ctrl_mod[i]>0)sd[i]=auto_flag;
		if(0==ctrl_mod[i])                   sd[i]=manu_flag;

		if(auto_flag==sd[i] && !cont_ma && 0==first_call_con_1){
			//母管中2炉运行、均为协调副，切手动
			if(2==gl_run_num && 2==ft_num){
				sd[i]=manu_flag;
		        auto_cut_ma[i]=10;
				fhxt_num=0;
			    loop[iloop].wCutWarn=47;
			}
			//母管中2炉运行、均为协调主，其中一个强制协调副
			if(2==gl_run_num && 2==zt_num && 1==(short)xz[xz_xh].xz[22]){
				ctrl_mod[i]=48;
				zt_num=zt_num-1;
			    loop[iloop].wCutWarn=48;
			}
			
			aa=looppara[iloop].fDifferFw*xz[xz_xh].xz[11+i]; //xz[11]——xz[20]分别代表#1、、、#10炉的调节AO变化限制
			if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>aa)cont_fwks[i]++;//阀位卡塞
			else                                              cont_fwks[i]=0;
            if(auto_test>=1 || 0==control_n[i])               cont_fwks[i]=0;//模拟实验，取消卡塞判断
            
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
		        auto_cut_ma[i]=10;
			    loop[iloop].wCutWarn=20;
			}
			else if(cont_fwks[i]>=(5*fhtj_cycle)){//阀位开卡塞，风负荷不够
				cont_fwks[i]=5*fhtj_cycle;
				sd[i]=manu_flag;
		        auto_cut_ma[i]=10;
			    loop[iloop].wCutWarn=21;
			}
			else if((aipoint[nfw[i]].av<(0.85*ai_run_l[nfw[i]]) || aipoint[nfw[i]].av>(1.15*ai_run_h[nfw[i]])) && control_n[i]>0){//阀位越限
				sd[i]=manu_flag;
		        auto_cut_ma[i]=10;
			    loop[iloop].wCutWarn=22;
			}
			else if(aipoint[AI_pz[i]].av<(0.5*ai_run_l[AI_pz[i]])){//Pz越限
				sd[i]=manu_flag;    
		        auto_cut_ma[i]=10;
				loop[iloop].wCutWarn=23;
			}
			else if(aipoint[AI_syj[i]].av<10 || aipoint[AI_syj[i]].av>190){//风温信号越限
				sd[i]=manu_flag;    
		        auto_cut_ma[i]=10;
				loop[iloop].wCutWarn=24;
			}

			if(y0_erro_cont>10 || -56==aipoint[ny0].nRet){//内环y故障
				sd[i]=manu_flag;    
		        auto_cut_ma[i]=10;
				loop[iloop].wCutWarn=30;
			}
			else if(fabs(e0)>looppara[iloop].fDifferInner){//偏差e越限
				sd[i]=manu_flag;    
		        auto_cut_ma[i]=10;
				loop[iloop].wCutWarn=31;
			}
			
			//锅炉、汽机事故情况下切手动	
			aa=ai_run_h[nfw[i]]+xz[xz_xh].xz[11+i];
			if(aipoint[nfw[i]].av>aa && e0>0.01 && control_n[i]>0){//锅炉熄火，切手动
				if((y_his[0]-y_his[10])<-xz[xz_xh].xz[9]){//压力快降，立即切手动
					sd[i]=manu_flag;    
		            auto_cut_ma[i]=10;
				    loop[iloop].wCutWarn=42;
				}
				if(1==cont_wr0_ys && e0>xz[xz_xh].xz[0]){ //调节能力不够，切手动
					sd[i]=manu_flag;    
		            auto_cut_ma[i]=10;
				    loop[iloop].wCutWarn=43;
				}
			}
			aa=ai_run_l[nfw[i]]-0.5*xz[xz_xh].xz[11+i];
			if(aipoint[nfw[i]].av<aa && e0<-0.01 && control_n[i]>0){//汽机打闸，切手动
				if((y_his[0]-y_his[10])>xz[xz_xh].xz[9]){//压力快升，立即切手动
					sd[i]=manu_flag;    
					auto_cut_ma[i]=10;
					loop[iloop].wCutWarn=44;
				}
				if(1==cont_wr0_ys && e0<-xz[xz_xh].xz[0]){//调节能力不够，切手动
					sd[i]=manu_flag;    
					auto_cut_ma[i]=10;
					loop[iloop].wCutWarn=45;
				}
			}
			if(y_zdcs[0]>=5 && y_zdcs[1]>=5){            //汽机DEH震荡，切手动
				sd[i]=manu_flag;    
		        auto_cut_ma[i]=10;
				loop[iloop].wCutWarn=46;
			}
		}
		if(auto_flag==sd[i] && ctrl_mod[i]>=2)zd_num++;
	}
	if(zd_num)xt_loop_auto=auto_flag;
	else      xt_loop_auto=manu_flag;
	//以上计算控制回路MA

	//计算投协调自动锅炉的总负荷
	for(j=0;j<fw_his_time;j++){
		dq_all_auto_his[j]=0.0;
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i] && ctrl_mod[i]>1)dq_all_auto_his[j]=dq_all_auto_his[j]+dqi_his[i][j];
		}
	}

	//计算负荷率最大和最小者。
	aa=-10000.0;bb=10000.0;n_max=-1;n_min=-1;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && ctrl_mod[i]>1){
	    	if(aa<aipoint[AI_fhxl[i]].av){aa=aipoint[AI_fhxl[i]].av;n_max=i;}//取最大
		    if(bb>aipoint[AI_fhxl[i]].av){bb=aipoint[AI_fhxl[i]].av;n_min=i;}//取最小
		}
	}
	if((aa-bb)>xz[xz_xh].xz[7]){//负荷率偏差大，全部调压
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i] && ctrl_mod[i]>1)control_n[i]=(short)max(control_n[i],2*fhtj_cycle);
		}
	}
	aa=-10000.0;bb=10000.0;n_max=-1;n_min=-1;
    for(i=0;i<nao_num;i++){//计算负荷最高、最低者
		if(auto_flag==sd[i] && control_n[i]>0){
			if(aa<aipoint[AI_fhxl[i]].av){aa=aipoint[AI_fhxl[i]].av;n_max=i;}//取最大
	        if(bb>aipoint[AI_fhxl[i]].av){bb=aipoint[AI_fhxl[i]].av;n_min=i;}//取最小
		}
	}


    //计算负荷到限情况:1——上限；-1——下限；0——正常
	gl_top_num=0;
	for(i=0;i<nao_num;i++){
        gl_top[i]=0;
		if(auto_flag==sd[i] && ctrl_mod[i]>1){
			if(aipoint[AI_fhxl[i]].av>98.0 || aipoint[AI_syj[i]].av>aipoint[AI_syj[i]].fRunHigh)gl_top[i]= 1; 
			if(aipoint[AI_fhxl[i]].av<2.0)                                                      gl_top[i]=-1; 
		}
		if(gl_top[i]>0)gl_top_num++;
		if(gl_top[i]<0)gl_top_num--;
	}


    //压力给定给定值计算
	if(auto_flag==xt_loop_auto){//限制变化幅度
		aa=max(0.01,xz[xz_xh].xz[10]);
	    if(SP[nsp]>(sp_1+aa))SP[nsp]=sp_1+aa;
	    if(SP[nsp]<(sp_1-aa))SP[nsp]=sp_1-aa;
	}

	e0=SP[nsp]-aipoint[ny0].av;//偏差

	//以下：计算母管调压炉的总外扰
	ddq=dq_all_auto_his[0]-dq_all_auto_his[wr_dy_time];
	dy=y_his[0] -y_his[wr_dy_time];
	fbwr=0.0;
	aa=xz[xz_xh].xz[4]; //△Dqm_wr
	bb=xz[xz_xh].xz[5]; //△Pm_wr
	cc=xz[xz_xh].xz[6]; //cont_wr0
	if((ddq>aa && dy<-bb) || (ddq<-aa && dy>bb)){//外扰发生
		if(ddq>aa)cont_wr0= (short)cc;//增负荷外扰
		else      cont_wr0=-(short)cc;//减负荷外扰
	}
	if((cont_wr0_1 * cont_wr0)<0 || (cont_wr0_1!=0 && 0==cont_wr0))cont_wr0_ys=3*wr_dy_time;
	if(cont_wr0_ys)cont_wr0=0;
	if(cont_wr0!=0){
		if(0==cont_wr0_1)fbwr=ddq;//初次进入外扰
		else 		     fbwr=dq_all_auto_his[0]-dq_all_auto_his[1];
		if(cont_wr0>0){fbwr=max(0.0,fbwr); if(e0<-xz[xz_xh].xz[0])fbwr=0.0;} //增负荷外扰：压力高，增负荷外扰前馈取消
		if(cont_wr0<0){fbwr=min(0.0,fbwr); if(e0> xz[xz_xh].xz[0])fbwr=0.0;} //减负荷外扰：压力低，减负荷外扰前馈取消
	}
    //以上：计算母管调压炉的总外扰
    
	//计算母管调压炉的总外扰跟踪
	aa=xz[xz_xh].xz[2]*xz[xz_xh].xz[4]; //△dq_wr
	bb=xz[xz_xh].xz[2]*xz[xz_xh].xz[5]; //△Pz_wr
	if(ddq> aa  && dy<-bb   && e0>-xz[xz_xh].xz[0])wr_gz_flag= (short)cc;//增负荷外扰跟踪,压力不是很高
	if(ddq<-aa  && dy> bb   && e0< xz[xz_xh].xz[0])wr_gz_flag=-(short)cc;//减负荷外扰跟踪,压力不是很低

	//计算各炉的内扰
	for(i=0;i<nao_num;i++){
		det_dqi[i]=dqi_his[i][0]-dqi_his[i][wr_dy_time];
		det_pz[i]=pz_his[i][0]-pz_his[i][wr_dy_time];
	    aa=xz[xz_xh].xz[21]*xz[xz_xh].xz[11+i];//△dq_nr
	    bb=1.0*xz[xz_xh].xz[5];                //△Pz_nr
	    if(det_dqi[i]> aa && det_pz[i]> bb && 0==cont_nr[i])cont_nr[i]= 2*wr_dy_time;//增负荷内扰
	    if(det_dqi[i]<-aa && det_pz[i]<-bb && 0==cont_nr[i])cont_nr[i]=-2*wr_dy_time;//减负荷内扰
	}

	//计算母管压力设定值改变标志
	if(zd_num>=2 && zd_num_his[5]==zd_num){
		if((SP[nsp]-sp_1)> 0.001)cont_sp=(short)max(cont_sp,fhtj_cycle);
    	if((SP[nsp]-sp_1)<-0.001)cont_sp=(short)min(cont_sp,-fhtj_cycle);
	}
	else cont_sp=0;
	
	//计算暂态:cont_zt1,cont_zt2
    ao_all_auto=0.0;//计算调压总负荷给定值
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i] && ctrl_mod[i]>1)ao_all_auto=ao_all_auto+aopoint[nao[i]].av;
	
	k=(short)min(2*xz[xz_xh].xz[25],(fw_his_time-1));aa=-10000.0;bb=10000.0;
	for(i=0;i<k;i++){
		aa=max(aa,ao_all_his[i]);
		bb=min(bb,ao_all_his[i]);
	}
	det_ao_all_max=aa-bb;
	aa=0.0;
	for(i=0;i<nao_num;i++)if(auto_flag==sd[i] && gf_mugyl_mod==ctrl_mod[i])aa=aa+xz[xz_xh].xz[11+i];
	if(0==zd_num)aa=10000.0;
	if(det_ao_all_max<aa){
		//计算cont_zt1: pid[0]、pid[2]，采用大Ti，快速缩小|e0|
		if(0==cont_zt1 && 0==cont_zt2){
			if(e0>xz[xz_xh].xz[0] && dy<0.01 && ao_all_auto<(dq_all_auto_his[0]+xz[xz_xh].xz[1])){//压力低不升、负荷给定不大，快增负荷
				cont_zt1=zt1_time;
			    cont=0;
		        e0_1=e0_1*max(xz[xz_xh].xz[23],0.0);
			    for(i=0;i<nao_num;i++)aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].av);
		        cont_sp=(short)max(cont_sp,fhtj_cycle);;
		    }
	        if(e0<-xz[xz_xh].xz[0] && dy>-0.01 && ao_all_auto>(dq_all_auto_his[0]-xz[xz_xh].xz[1])){//压力高不降、负荷给定不小，快减负荷
		        cont_zt1=zt1_time;
			    cont=0;
		        e0_1=e0_1*max(xz[xz_xh].xz[23],0.0);
			    for(i=0;i<nao_num;i++)aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].av);
		        cont_sp=(short)min(cont_sp,-fhtj_cycle);
	        }
		}

		//计算cont_zt2: pid[1]、pid[3]，采用小Ti，快速缩小|e0|
	    if(0==cont_zt2 && cont_zt1<(short)(0.7*zt1_time)){
			if((e0>1.5*xz[xz_xh].xz[0] && dy<-xz[xz_xh].xz[5]) || e0>2.0*xz[xz_xh].xz[0] || cont_wr0>0){ //压力低快降、过低、增负荷外扰，快增负荷
				cont_zt2=(short)(2*pidloop[pid_loop[controler0]].pid[1]);
			    cont=0;
		        e0_1=e0_1*max(xz[xz_xh].xz[23],0.0);
			    for(i=0;i<nao_num;i++)aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].av);
		        if(0==cont_wr0)cont_sp=(short)max(cont_sp,(2.0*fhtj_cycle));
			}
			if((e0<-1.5*xz[xz_xh].xz[0] && dy>xz[xz_xh].xz[5]) || e0<-2.0*xz[xz_xh].xz[0] || cont_wr0<0){//压力高快升、过高、减负荷外扰，快减负荷
		        cont_zt2=(short)(2*pidloop[pid_loop[controler0]].pid[1]);
			    cont=0;
		        e0_1=e0_1*max(xz[xz_xh].xz[23],0.0);
			    for(i=0;i<nao_num;i++)aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].av);
		        if(0==cont_wr0)cont_sp=(short)min(cont_sp,-(2.0*fhtj_cycle));
			}
		}
	}

	//计算n时间均值:n_aver_his[i][0]
	k=min(fhtj_cycle,fw_his_time);
	for(i=0;i<nao_num;i++){
		n_aver_his[i][0]=0.0;
		for(j=0;j<k;j++)n_aver_his[i][0]=n_aver_his[i][0]+n_his[i][j];
        n_aver_his[i][0]=n_aver_his[i][0]/(float)k;

		j=ids[ids_xh].PointID[18];//送opu记录
		if(type_ai==ids[ids_xh].PointType[18] && j>=0 && (j+i)<ai_num){aipoint[j+i].av=n_aver_his[i][0];aipoint[j+i].nRet=0;}
	}
	
	//计算7周期内各炉的负荷(给粉机)的震荡次数
	k=(short)min(7*fhtj_cycle,(fw_his_time-1));
	for(i=0;i<nao_num;i++){
	    fw_hgh_cs[i]=0;fw_low_cs[i]=0;
		aa=xz[xz_xh].xz[27]*1000.0/n_lc[i];//振幅
	    l=0;
	    for(j=k;j>0;j--){
		    if(l!= 1 && n_his[i][j]<(n_aver_his[i][j]+aa) && n_his[i][j-1]>(n_aver_his[i][j-1]+aa)){fw_hgh_cs[i]++;l= 1;}//越上限
		    if(l!=-1 && n_his[i][j]>(n_aver_his[i][j]-aa) && n_his[i][j-1]<(n_aver_his[i][j-1]-aa)){fw_low_cs[i]++;l=-1;}//越下限
		}
		fwzd_cs[i]=(short)min(fw_hgh_cs[i],fw_low_cs[i]);
	}
	
	//计算ao_all_auto在给粉控制回路7个周期内的震荡次数

	k=(short)min((7.0*j),(fw_his_time-1)); ao_all_h_cs=0; ao_all_l_cs=0;
	
	aa=0.0;
	for(i=0;i<nao_num;i++)if(auto_flag==sd[i] && gf_mugyl_mod==ctrl_mod[i])aa=aa+xz[xz_xh].xz[11+i];
	aa=0.4*aa; if(0==zd_num)aa=10000.0;//振幅
	
	l=0;
	for(i=k;i>0;i--){
	    if(l!= 1 && ao_all_his[i]<(ao_all_aver_his[i]+aa) && ao_all_his[i-1]>(ao_all_aver_his[i-1]+aa)){ao_all_h_cs++;l= 1;}//越上限
	    if(l!=-1 && ao_all_his[i]>(ao_all_aver_his[i]-aa) && ao_all_his[i-1]<(ao_all_aver_his[i-1]-aa)){ao_all_l_cs++;l=-1;}//越下限
	}
	ao_all_hl_cs=(short)min(ao_all_h_cs,ao_all_l_cs);
	if(ao_all_h_cs>=5 && ao_all_h_cs>=5 && 0==cont_zn)cont_zn=2*j;
	if(cont_wr0!=0 || cont_zt2!=0)cont_zn=0;

	//自动控制循环体
	if(auto_flag==xt_loop_auto){ //回路自动
		if(cont)du=0.0;
	    else{
			cont=(short)max(1,pidloop[pid_loop[controler0]].pid[4]);
			if(cont_zn)aa=0.5;
	        else       aa=1.0;
	        du=pid(aa*pidloop[pid_loop[controler0]].pid[0],pidloop[pid_loop[controler0]].pid[1],
			          pidloop[pid_loop[controler0]].pid[2],pidloop[pid_loop[controler0]].pid[3],
			          pidloop[pid_loop[controler0]].pid[4],pidloop[pid_loop[controler0]].pid[5]*zd_num,
			          pidloop[pid_loop[controler0]].pid[6],pidloop[pid_loop[controler0]].pid[7],
			          pidloop[pid_loop[controler0]].pid[8],&e0, &e0_1, &ud_1);
		}
		du=du+fb0;

        if(0==cont_wr0){
			if(gl_top_num==zd_num && e0>0.5*xz[xz_xh].xz[0] && dy<0.01 && du<0.0)du=0.0;//稳态，全部到上限，压力低上升慢，不减负荷，2016-11-10，齐鲁，负荷不够
//		    if(gl_top_num ==-zd_num && e0<-0.5*xz[xz_xh].xz[0] && du>0.0)du=0.0;//全部到下限，压力高稳态，不增负荷，2016-04-02
		}

	}
	else{
		du=0.0;
		e0_1=e0;
		ud_1=0.0;
		cont=0;
	    cont_zt1=0;
		cont_wr0=0;
        cont_wr0_ys=0;
	    wr_gz_flag=0;
		cont_zn=0;
		cont_zt2=0;
		cont_sp=0;
	}
	
	//计算各炉的XT2：contrlo_n[i]>0，n调节；否则，n保持
	for(i=0;i<nao_num;i++){ 
		if(ctrl_mod[i]!=3)control_n[i]=(short)max(2,control_n[i]);
		else{
//			if(cont_sp!=0)   control_n[i]=(short)max(control_n[i],2*fhtj_cycle);
			if(cont_wr0!=0)  control_n[i]=(short)max(control_n[i],2*fhtj_cycle);
			if(gl_top_num!=0)control_n[i]=10;
			if(cont_nr[i]!=0){
				if(0==cont_nr_1[i] && 0==control_n[i])aopoint[nao[i]].av=dqi_his[i][wr_dy_time+10];//负荷给定值为内扰发生前时刻的锅炉负荷
				control_n[i]=(short)max(control_n[i],2*fhtj_cycle);
			}
		}
		if(ctrl_mod[i]<2 || manu_flag==sd[i])control_n[i]=(short)max(0,control_n[i]); 
	}

	//计算各炉的负荷分配系数alfa[i]、alfa_wr[i]
    aa=0.0;bb=0;aoi_hl_min=10000.0;
    for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && ctrl_mod[i]>=2 && control_n[i]>0){
			if((du>0.0 && gl_top[i]<1) || (du<0.0 && gl_top[i]>-1)){
				aa=aa+ai_run_h[nfw[i]]-ai_run_l[nfw[i]];  
                aoi_hl_min=min(aoi_hl_min,(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]));
			}
			bb=bb+ai_run_h[nfw[i]]-ai_run_l[nfw[i]];
		}
	}
	aa=max(1.0,aa);bb=max(1.0,bb);
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && ctrl_mod[i]>=2 && control_n[i]>0){
			if((du>0.0 && gl_top[i]<1) || (du<0.0 && gl_top[i]>-1))alfa[i]=(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/aa;
            alfa_wr[i]=(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/bb;
		}
	}

	//负荷率平衡
	if(auto_flag==xt_loop_auto){
		aa=5.0; bb=0.5*xz[xz_xh].xz[7];
		for(i=0;i<nao_num;i++) if(3==ctrl_mod[i] && control_n[i]>0)aa=max(aa,bb);//副调参与协调，放宽平衡限制
		bb=min(1.0,(0.02*aoi_hl_min));
		if(n_min>=0 && n_max>=0 && n_min!=n_max && fabs(du)<bb && 0==cont_wr0 && 0==gl_top_num){
			if((aipoint[AI_fhxl[n_max]].av-aipoint[AI_fhxl[n_min]].av)>aa){
				if(du>0.0){alfa[n_min]=alfa[n_min]+alfa[n_max];alfa[n_max]=0.0;}
				else      {alfa[n_max]=alfa[n_min]+alfa[n_max];alfa[n_min]=0.0;}
			}
	    }
	}

    //计算控制输出U
	for(i=0;i<nao_num;i++){ 
		if(ctrl_mod[i]>=2 && control_n[i]>0 && 0==dipoint[DI_cp_gfj[i]].dv && zd_num>=2){//母管压力控制模式
			if(auto_flag==sd[i]){
				aa=xz[xz_xh].xz[11+i]; 
				if(aoi_1[i]>(aipoint[nfw[i]].av+aa) && du>0.0)alfa[i]=0.0;
				if(aoi_1[i]<(aipoint[nfw[i]].av-aa) && du<0.0)alfa[i]=0.0;

				aopoint[nao[i]].av=aopoint[nao[i]].av+alfa[i]*du;

		        aa=0.002*ai_run_h[nfw[i]];
				if(cont_wr0>0 || wr_gz_flag>0)aopoint[nao[i]].av=max(aopoint[nao[i]].av,(aipoint[nfw[i]].av+aa));//增负荷外扰 
		        if(cont_wr0<0 || wr_gz_flag<0)aopoint[nao[i]].av=min(aopoint[nao[i]].av,(aipoint[nfw[i]].av-aa));//减负荷外扰 
				

				//外扰前馈输出
				if(cont_wr0!=0){
					aopoint[AO_fbwr[i]].av=aopoint[AO_fbwr[i]].av+alfa_wr[i]*fbwr;
					if(0==cont_wr0_1){
						if(cont_wr0>0)aopoint[AO_fbwr[i]].av=alfa_wr[i]*fbwr + fbwr_limit;//增负荷外扰前馈输出
			            else          aopoint[AO_fbwr[i]].av=alfa_wr[i]*fbwr - fbwr_limit;//减负荷外扰前馈输出
					}
				}
				else if(cont_sp>0)   aopoint[AO_fbwr[i]].av= 0.4*fbwr_limit;// 20,增加母管压力设定值，各炉送风快速跟踪负荷给定（增加，送风先行）
				else if(cont_sp<0)   aopoint[AO_fbwr[i]].av=-0.4*fbwr_limit;//-20,减小母管压力设定值，各炉送风快速跟踪给粉转速（降低，送风后减）
				else if(wr_gz_flag>0)aopoint[AO_fbwr[i]].av= 0.6*fbwr_limit;// 30,增负荷外扰跟踪,各炉送风快速跟踪负荷给定（增加，送风先行）
				else if(wr_gz_flag<0)aopoint[AO_fbwr[i]].av=-0.6*fbwr_limit;//-30,减负荷外扰跟踪,各炉送风快速跟踪给粉转速（降低，送风后减）
				else aopoint[AO_fbwr[i]].av=0.0;
			}
		}
		else{
			aopoint[nao[i]].av=aipoint[nfw[i]].av;
		    aopoint[AO_fbwr[i]].av=0.0;
			cont_fwks[i]=0;
		}
	}
    
	//母管上只有一台锅炉运行且投压力自动，外扰输出=10，告知对方。
	if(1==gl_run_num){
		for(i=0;i<nao_num;i++){
			if(1==gl_run[i] && ctrl_mod[i]>0)aopoint[AO_fbwr[i]].av=10.0;
		}
	}

	k=0;
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i] && fwzd_cs[i]>=7)k++;//母管上振荡锅炉的数量
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			//3炉以上运行振荡炉停止调节
			if(gl_run_num>=3 && (zd_num-k)>=2 && k<=2 && fwzd_cs[i]>=7)control_n[i]=-3*fhtj_cycle;

			if(control_n[i]<1)aopoint[nao[i]].av=aipoint[nfw[i]].av;

			aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
		}
	}

	if(loop[iloop].nCutWarnxh==loop_display){
		for(i=0;i<10;i++){
			ProcessValue[1][i]=0;
			ProcessValue[0][i]=0;
		}
		
		for(j=0;j<4;j++){
			ProcessValue[1][j]=alfa[j];
			ProcessValue[0][j]=control_n[j];
		}
		
		ProcessValue[1][4]=ao_all_hl_cs;     
		ProcessValue[0][4]=cont_zn;    
		ProcessValue[1][5]=det_ao_all_max;     
		ProcessValue[0][5]=cont_zt1;    
		ProcessValue[1][6]=controler0;
	    ProcessValue[0][6]=cont_zt2;
		ProcessValue[1][7]=dy;
	    ProcessValue[0][7]=ddq;
		ProcessValue[1][8]=gl_top_num;
	    ProcessValue[0][8]=cont_wr0;//+wr_gz_flag;
		ProcessValue[1][9]=e0;
	    ProcessValue[0][9]=du;

		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa[i];
				ProcessValue[0][i]=cont_nr[i];
			}
		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa[i];
			    ProcessValue[0][i]=gl_top[i];
			}
		}
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=alfa[i];
			    ProcessValue[0][i]=alfa_wr[i];
			}
		    ProcessValue[1][9]=e0;
	        ProcessValue[0][9]=du;
		}
		
		if(4==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=y_zdcs[1];
	        ProcessValue[0][0]=y_zdcs[0];
			ProcessValue[1][2]=cont_sp;
	        ProcessValue[0][2]=aoi_hl_min;
		    ProcessValue[1][3]=gl_run_num;
		    ProcessValue[0][3]=gl_top_num;
		}
		if(5==(short)xz[xz_xh].xz[29]){
			for(i=0;i<9;i++){
				ProcessValue[1][i]=fwzd_cs[i];
			    ProcessValue[0][i]=control_n[i];
			}
		}
		if(6==(short)xz[xz_xh].xz[29]){
			for(i=0;i<nao_num;i++){
				ProcessValue[1][i]=aopoint[nao[i]].av-aipoint[nfw[i]].av;
				ProcessValue[0][i]=cont_fwks[i];
			}
		}
		if(7==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=n_his[i][2];
				ProcessValue[0][i]=n_his[i][0];
			}
		}
		if(8==(short)xz[xz_xh].xz[29]){
			for(i=0;i<9;i++)ProcessValue[1][i]=alfa[i];
			ProcessValue[1][9]=n_max;
			ProcessValue[0][9]=n_min;
		}
		if(9==(short)xz[xz_xh].xz[29]){
			for(i=0;i<9;i++){
				ProcessValue[1][i]=ao_all_aver_his[20*i];
				ProcessValue[0][i]=ao_all_his[20*i];
			}
		}
		if(10==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=gl_run[i];
			    ProcessValue[0][i]=control_n[i];
			}
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa[i];
			    ProcessValue[0][i]=control_n[i];
			}
		}

		i=(short)xz[xz_xh].xz[29];
		if(i>=21 && i<31 && i<(21+nao_num)){
			i=i-21;
			for(j=0;j<10;j++){
				ProcessValue[1][j]=n_his[i][20*j];
				ProcessValue[0][j]=n_aver_his[i][20*j];
			}
		}
		i=(short)xz[xz_xh].xz[29];
		if(i>=31 && i<41 && i<(31+nao_num)){
			i=i-31;
			for(j=0;j<10;j++){
				ProcessValue[1][j]=xz[xz_xh].xz[27]*1000.0/n_lc[i];
				ProcessValue[0][j]=n_his[i][20*j]-n_aver_his[i][20*j];
			}
		}
		i=(short)xz[xz_xh].xz[29];
		if(i>=41 && i<51 && i<(41+nao_num)){
			i=i-41;
			for(j=0;j<10;j++){
				ProcessValue[1][j]=pz_his[i][20*j];
				ProcessValue[0][j]=dqi_his[i][20*j];
			}
		}
		if(52==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=fw_hgh_cs[i];
				ProcessValue[0][i]=fw_low_cs[i];
			}
		}
		if(53==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=sd[i];
				ProcessValue[0][i]=zd_num_his[i];
			}
		}
		if(54==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=y_his[20*j];
				ProcessValue[0][j]=y_aver_his[20*j];
			}
		}
		if(55==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ao_all_auto;
				ProcessValue[0][j]=dq_all_auto_his[10*j];
			}
		}
		if(56==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ao_all_his[20*j];
				ProcessValue[0][j]=ao_all_aver_his[20*j];
			}
		}
		if(60==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ctrl_mod[j];
				ProcessValue[0][j]=ctrl_mod_1[j];
			}
			ProcessValue[1][9]=fhxt_num;
			ProcessValue[0][9]=fhxt_num_1;
		}
		if(61==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ai_mod_his[1][30*j];
				ProcessValue[0][j]=ai_mod_his[0][30*j];
			}
			ProcessValue[1][8]=ai_mod_his[1][299];
			ProcessValue[1][9]=det_mod[1];
			ProcessValue[0][8]=ai_mod_his[0][299];
			ProcessValue[0][9]=det_mod[0];
		}
		if(62==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ai_mod_his[3][20*j];
				ProcessValue[0][j]=ai_mod_his[2][20*j];
			}
			ProcessValue[1][8]=ai_mod_his[3][299];
			ProcessValue[1][9]=det_mod[3];
			ProcessValue[0][8]=ai_mod_his[2][299];
			ProcessValue[0][9]=det_mod[2];
		}
		if(63==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=ctrl_mod[j];
				ProcessValue[0][j]=ctrl_mod_1[j];
			}
			ProcessValue[1][9]=zt_num;
			ProcessValue[0][9]=ft_num;
		}
		if(64==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][8]=cont_wr0_ys;
			ProcessValue[1][9]=wr_gz_flag;
		}
		if(65==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=det_dqi[j];
				ProcessValue[0][j]=det_pz[j];
			}
		}
		if(66==(short)xz[xz_xh].xz[29]){
			for(j=0;j<10;j++){
				ProcessValue[1][j]=cont_nr_1[j];
				ProcessValue[0][j]=cont_nr[j];
			}
		}
	}
	
	sp_1=SP[nsp];
	
	aipoint[nao_all].av=0.0;
	for(i=0;i<nao_num;i++){
        aipoint[nao_all].av=aipoint[nao_all].av+aopoint[nao[i]].av;
		MA[nma[i]]=sd[i];
	}
	aipoint[nao_all].nRet=0;

    //向各炉发送协调控制信息
	for(i=0;i<nao_num;i++){
		if(control_n[i]>0)SetDO(DO_fhxt2[i],1);//給粉机  调节
		else              SetDO(DO_fhxt2[i],0);//给粉机不调节
        
		//以斜坡方式输出调压锅炉数量给各炉dcsi，2019-10-06
		aa=(float)fhxt_num;
		if(fhxt_num>fhxt_num_1)aa=aa+0.4;
	    if(aopoint[AO_xtnum[i]].av>(aa+0.5))aopoint[AO_xtnum[i]].av=aa;
	    else                                aopoint[AO_xtnum[i]].av=aopoint[AO_xtnum[i]].av+0.005;
	    aopoint[AO_xtnum[i]].av=max(aa,aopoint[AO_xtnum[i]].av);
		if(ctrl_mod[i]==48)aopoint[AO_xtnum[i]].av=aopoint[AO_xtnum[i]].fLimitHigh;


		//利用外扰前馈量实现给粉机切手动
		if(auto_cut_ma[i]>0)aopoint[AO_fbwr[i]].av= 175.0;
        if(auto_cut_ma[i]<0)aopoint[AO_fbwr[i]].av=-175.0;
        if(1==auto_cut_ma[i] || -1==auto_cut_ma[i])aopoint[AO_fbwr[i]].av=0.0;
	}
	
	for(i=0;i<nao_num;i++){
		ctrl_mod_1[i]=ctrl_mod[i];
		fw_run_h_1[i]=ai_run_h[nfw[i]];
		fw_run_l_1[i]=ai_run_l[nfw[i]];
		aoi_1[i]=aopoint[nao[i]].av;
		cont_nr_1[i]=cont_nr[i];

		for(j=fw_his_time-1;j>0;j--){
			dqi_his[i][j]=dqi_his[i][j-1];
			n_his[i][j]=n_his[i][j-1];
		    pz_his[i][j]=pz_his[i][j-1];
		}
		
		for(j=299;j>0;j--)ai_mod_his[i][j]=ai_mod_his[i][j-1];
        ai_mod_his[i][0]=aipoint[AI_mod[i]].av;
	}
	
	for(j=fw_his_time-1;j>0;j--){
		y_his[j]=y_his[j-1];
		y_aver_his[j]=y_aver_his[j-1];
		ao_all_his[j]=ao_all_his[j-1];
		ao_all_aver_his[j]=ao_all_aver_his[j-1];
	}
	
	//计算ao_all_auto初值和时间均值的初值
	ao_all_his[0]=aipoint[nao_all].av;
	j=(short)max(1,xz[xz_xh].xz[25]); j=(short)min(j,(fw_his_time-1));//母管压力振荡周期
	for(i=0;i<j;i++)aa=aa+ao_all_his[i];
    ao_all_aver_his[0]=aa/(float)j;
	
	for(j=9;j>0;j--)zd_num_his[j]=zd_num_his[j-1];
	zd_num_his[0]=zd_num;
	cont_wr0_1=cont_wr0;
	fhxt_num_1=fhxt_num;
	con_mgyl_call=5;
	xz28_1=xz[xz_xh].xz[28];
	mgyl_cutlow_1=aipoint[ny0].fCutLow;
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}


