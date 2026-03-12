/****************************** con_gf.c *******************************/
/* 本程序适用于：55-410t/h煤粉炉。
 (1) 该炉由4-gfj_num台给粉机分别将燃料由一次风吹入炉膛;
 (2) 4-gfj_num台给粉机的AO序号、给粉机启停控制的DO序号、直炊式风扇磨煤机电流AI点序号连续排列；
 (3) 控制模式:0，主汽流量，调节给粉机转速控制本炉负荷;                           0.00—0.75
              1，主汽压力，调节给粉机转速控制主汽压力;                           0.75—1.75
			  2，负荷协调主，调节给粉机转速控制来自于Pm_dcs的负荷给定。          1.75—2.75
			  3，负荷协调副，配合主调，调节给粉机转速控制来自于Pm_dcs的负荷给定。2.75—3.75
 (4)前馈：内环fb0[0]—汽包压力，单炉主汽压力时起作用；fb0[1]—主汽流量，外扰时起作用。
          外环fb1[0]—汽机进汽流量；                  fb1[1]—总减温水流量。
（5）外扰：cont_wr_ys：外扰结束后，延迟cont_wr_ys时间，才能进入下一轮外扰判断；
 (6)cont1_zt—偏差大，快速调节；cont1_stop—外环停止调节时间，>0时sp0停止增加；<0时sp0内环停止减小。cont0_stop:内环停止调节时间，n保持；
 (7)利用内环Kz限制e0偏差，但内环积分不分离，可将de=1000。
 (8)一次风压（速）超过运行上（下）限，n降到下限，报警切手动，一次风压（速）运行上（下）限由司炉设定。
 (10) 锅炉熄火/汽机打闸，调节能力不够时切手动。
 (11) DEH振荡，导致压力波动，统计20秒内压力震荡次数y1_zdcs[2]，若大于2次切手动。
 (12) cont_n_low—转速到下限计时准备切给粉机计时时间。
（13）xz[11]：0——不工作；1——自动停一台给粉机；2——提示司炉停给粉机；
	  ctrl_n：1——控制调节工作；0——控制调节暂停（ao保持）。
 (14)给粉机启停：gfj_qt_nai[5]:给粉机启停设置的AI点，对应SP存储给粉机AO在point中的序号0--(nao_num-1)，0--上层#1角，(nao_num-1)--下层#4角。
                 AI[gfj_qt_nai[0]]=要停给粉机提示显示， AI[gfj_qt_nai[1]]=cont_cp，AI[gfj_qt_nai[2]]=cont_start。
（15）cfb_gm_state[i]: 1——供煤正常；-1——断煤；
      断煤发生：保持本AO不变，增加其它AO，报警75；
	  断煤恢复：保持本AO不变，降低其它AO，报警76；20秒后如果不再发生断煤，按上下限分配重新AO[i]。
 */
#include "proj.h"
void con_gf(const short iloop,const short nao_num)
{
	static float e1_1,ud1_1,sp1_1,e0_1,ud0_1,sp0_1,ni_his[gfj_num][600],ycfy_his[gfj_num][600];
	static float fb0_1[2],fb1_1[2],fbdq_pm_1=0.0,wr_test_1[2],y1_run_h_1,y0_run_h_1,y0_run_l_1;
	static float y1_aver_his[dq_his_time],y1_his[dq_his_time],y0_his[dq_his_time],xtnum_his[300];
	static float ao_his[gfj_num][fw_his_time],n_his[fw_his_time],n_aver_his[fw_his_time],fw_run_h_1[gfj_num],fw_run_l_1[gfj_num];
	static short gml_erro_cont[gfj_num],cfb_gml_cont[gfj_num],cfb_gm_state_1[gfj_num],cfb_gmj_dm_ctrl,cfb_dm_num_1;//CFB锅炉
	static short cont0,cont1,cont1_zt,cont1_stop,cont0_stop,cont0_stop_1,cont_wr_1,cont_sp1,ctrl_n_1,cont_zn,cont_jws_h,cont_n_run_hl_change;
	static short ifb0_1[2],ifb1_1[2],gfj_qt_xh_1[5],gfj_qt_num_1,cont_cp_display,cont_n_top_1;
	static short cont_cp_1,cont_start,ycfyg_flag[gfj_num],cont_n_low,n_low_cut_flag,cont_n_top,spdq_erro_cont,pqm_state_1[2],cont_set_auto; 
	static short cont_wr_ys,cont_p1,ycfy_erro_cont[gfj_num],fw_erro_cont[gfj_num],y0_erro_cont,y1_erro_cont,fbwr_erro_cont;
	static short run_xh,stop_xh,gfj_qd_ys[gfj_num],wr_gz_flag,n_top_num_1,gfj_run_1[gfj_num];
	static short all_ao_ma_his[10],zd_num_his[10],sd_his[gfj_num][10],gf_control_mod_1,gf_loop_auto_1;
	float  y1,e1,du1,y0,e0,du0,alfa_u0[gfj_num],cfb_gml[gfj_num];
	float  fb1[2],fb0,fbdq,dy1,dy0,aa,bb,cc,det_n,det_n_run_hl,det_ao,ao_aver[gfj_num],det_fhxt,det_y1;
	short  i,j,k,l,sd[gfj_num],zd_num,display0,display1,Ti0,y1_zdcs[2],n_zdcs[2],n_cycle,pid_test;
	short  stop_num_all,nma_all_AO,gfj_qt_num,gfj_qt_nai[5],gfj_qt_xh[5],gfj_run[gfj_num];//stop_xh_display,run_xh_display,
	short  time_ycfy,n_top_num,gfj_run_num,zt1_time,zd_num_min,ctrl_n,pqm_state[2];

	short  pid_loop[4],cfb_dm_time,cfb_gm_time,cfb_dm_num;
	short  ny0,ny1,nsp0,nsp1,modxh,xz_xh,ids_xh,nao[gfj_num],nfw[gfj_num],nma[gfj_num];
	short  AI_spdq,AI_fbWR,AI_xtnum,AO_mod,DO_cp_gfj,DO_gfj[2*gfj_num],DI_gfj[2*gfj_num],AI_gmll[gfj_num];
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	for(i=0;i<gfj_num;i++){alfa_u0[i]=0.0;cfb_gml[i]=0.0;AI_gmll[i]=-1;}
	for(i=0;i<5;i++){gfj_qt_nai[i]=-1;gfj_qt_xh[i]=-1;}
	for(i=0;i<2*gfj_num;i++){DO_gfj[i]=-1;DI_gfj[i]=-1;}

	//计算内、外环控制器、被控量AI点及其设定值等序号
	for(i=0;i<2;i++){//0—主汽流量暂态，1—压力
		pid_loop[i]=loop[iloop].npidloop[i];      if(pid_loop[i]<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//无控制器,返回
	}
	if(nao_num>gfj_num || nao_num<1)                               {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数为零（防止内存溢出）
	nao[0]=loop[iloop].nao;
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)   {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;              if(ny1<0   || ny1>=ai_num)   {loop[iloop].wCutWarn=6;loop_call[iloop]=0;return;}//外环被控量AI点序号
	nsp0=aipoint[ny0].nSPPacketOffset;if(nsp0<0  || nsp0>=sp_num)  {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	nsp1=aipoint[ny1].nSPPacketOffset;if(nsp1<0  || nsp1>=sp_num)  {loop[iloop].wCutWarn=8;loop_call[iloop]=0;return;}//外环设定值数组序号
	modxh=loop[iloop].nModxh;         if(modxh<0 || modxh>=mod_num){loop[iloop].wCutWarn=9;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;            if(xz_xh<0 || xz_xh>=xz_num) {loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;};//校正参数数组序号
	ids_xh=loop[iloop].nids;        if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;};//辅助io数组序号

	//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	if(pidloop[pid_loop[0]].pid[1]>9999.0 || pidloop[pid_loop[1]].pid[1]>9999.0)pid_test=1;
	else                                                                        pid_test=0;
 	
	gf_control_mod=MOD[modxh];
       
	zd_num=0;
	for(i=0;i<nao_num;i++){
		nao[i]=nao[0]+i;                        if(nao[i]<0 || nao[i]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO点序号
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		sd[i]=MA[nma[i]];
	    ao_his[i][0]=aopoint[nao[i]].av;
		ni_his[i][0]=aipoint[nfw[i]].av;
		if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		else                       fw_erro_cont[i]=0;
		if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;
		if(auto_flag==MA[nma[i]])zd_num++;
	}

	AI_spdq=ids[ids_xh].PointID[0]; if(type_ai != ids[ids_xh].PointType[0] || AI_spdq<0   || AI_spdq  >=ai_num){loop[iloop].wCutWarn=100;loop_call[iloop]=0;return;}//负荷给定，自协调DCS
	AI_fbWR=ids[ids_xh].PointID[1]; if(type_ai != ids[ids_xh].PointType[1] || AI_fbWR<0   || AI_fbWR  >=ai_num){loop[iloop].wCutWarn=101;loop_call[iloop]=0;return;}//外扰前馈，自协调DCS
	AI_xtnum=ids[ids_xh].PointID[2];if(type_ai != ids[ids_xh].PointType[2] || AI_xtnum<0  || AI_xtnum >=ai_num){loop[iloop].wCutWarn=102;loop_call[iloop]=0;return;}//协调个数，自协调DCS
	j=ids[ids_xh].PointID[3];       if(type_di != ids[ids_xh].PointType[3] ||        j<0  ||         j>=di_num){loop[iloop].wCutWarn=103;loop_call[iloop]=0;return;}//转速控制标志，自协调DCS
    ctrl_n=dipoint[j].dv;
	AO_mod=ids[ids_xh].PointID[4];  if(type_ao != ids[ids_xh].PointType[4] || AO_mod<0    || AO_mod   >=ao_num){loop[iloop].wCutWarn=104;loop_call[iloop]=0;return;}//控制模式，送协调DCS
	j=ids[ids_xh].PointID[5];
	if((short)xz[xz_xh].xz[15]>=0){
		if(type_do != ids[ids_xh].PointType[5] || j<0 || j>=do_num){loop[iloop].wCutWarn=105;loop_call[iloop]=0;return;}
        DO_cp_gfj=j;
	}
	else{//给粉机不投切，放开主汽压力运行上下限
        DO_cp_gfj=-1;
		ai_run_h[ny1]=aipoint[ny1].fLimitHigh;
		ai_run_l[ny1]=aipoint[ny1].fLimitLow;
	}

	//CFB的给煤流量
	j=ids[ids_xh].PointID[13];
	if(type_ai==ids[ids_xh].PointType[13] && j>=0 && (j+nao_num)<ai_num){for(i=0;i<nao_num;i++)AI_gmll[i]=j+i;}

	//给粉机启（停）DO、DI点,运行标志：1——运行；0——停止
	j=ids[ids_xh].PointID[16];//上层#1角启DO点序号，停序号为j+1
	if(type_do == ids[ids_xh].PointType[16] && j>=0 && (j+2*nao_num-1)<do_num)  {for(i=0;i<2*nao_num;i++)DO_gfj[i]=j+i;}
	else                                                                        {loop[iloop].wCutWarn=116;loop_call[iloop]=0;return;}

	//计算给粉机是否运行：1——运行；0——停止
	gfj_run_num=0;
	for(i=0;i<nao_num;i++){
		j=DO_gfj[2*i];     //启动DO点
		k=dopoint[j].nDIID;
		if(k>=0 && k<di_num){
		    DI_gfj[2*i]=k;
			if(0==dipoint[k].nRet)gfj_run[i]=dipoint[k].dv;
			else                  gfj_run[i]=dopoint[j].dv;
		}
		else                      gfj_run[i]=dopoint[j].dv;
		
		j=DO_gfj[2*i+1];  //停止DO点
		k=dopoint[j].nDIID;	if(k>=0 && k<di_num)DI_gfj[2*i+1]=k;
		
		if(gfj_run[i])gfj_run_num++;
	}
	
	//CFB断煤计算
	cfb_dm_num=0;
	cfb_dm_time=(short)max(1,xz[xz_xh].xz[17]);
	cfb_gm_time=2*cfb_dm_time;
	for(i=0;i<nao_num;i++){
		if(AI_gmll[i]>=0){
			cfb_gml[i]=aipoint[AI_gmll[i]].av;
			if(aipoint[AI_gmll[i]].nRet==0){
                gml_erro_cont[i]=0;
				
				//回路自动时，启动给煤机时给粉机直接转变为自动状态
				if(auto_flag==gf_loop_auto && 0==gfj_run_1[i] && 1==gfj_run[i] && manu_flag==sd[i] && 0==getfirstcall_con()){
					sd[i]=auto_flag;
					loop[iloop].wCutWarn=78;
				}
				
				if(aipoint[AI_gmll[i]].av<(0.5*ai_run_l[AI_gmll[i]]) && auto_flag==sd[i]){//断煤计数
					cfb_gml_cont[i]=(short)min(0,cfb_gml_cont[i]);
					cfb_gml_cont[i]--;
				}
				else if(aipoint[AI_gmll[i]].av>(0.9*ai_run_l[AI_gmll[i]]) && ao_his[i][0]>(0.9*ai_run_l[nfw[i]]) && auto_flag==sd[i] && 1==gfj_run[i]){//来煤计数
					cfb_gml_cont[i]=(short)max(0,cfb_gml_cont[i]);
					cfb_gml_cont[i]++;
				}
				else cfb_gml_cont[i]=0;
			}
			else{gml_erro_cont[i]++;cfb_gml_cont[i]= 1000;}
		}
		else    {gml_erro_cont[i]=0;cfb_gml_cont[i]= 1000;}
		if(gml_erro_cont[i]> 1000)  gml_erro_cont[i]=1000;
		if(cfb_gml_cont[i] <-1000)  cfb_gml_cont[i]=-1000;	
		if(cfb_gml_cont[i] > 1000)	cfb_gml_cont[i]= 1000;
		
		//投自动瞬间，初始化给煤状态
		if(0==sd_his[i][2] && 1==sd[i] && cfb_gml_cont[i]>0){cfb_gml_cont[i]=1000; cfb_gm_state_1[i]=1;}
		if(0==sd_his[i][2] && 1==sd[i] && cfb_gml_cont[i]<0){cfb_gml_cont[i]=-1000;cfb_gm_state_1[i]=-1;}

		if((cfb_gml_cont[i]<-cfb_dm_time    &&  1==cfb_gm_state_1[i]) || cfb_gml_cont[i]<-(5*cfb_dm_time))cfb_gm_state[i]=-1;//断煤
		if((cfb_gml_cont[i]>(cfb_gm_time-5) && -1==cfb_gm_state_1[i]) || cfb_gml_cont[i]> (5*cfb_dm_time))cfb_gm_state[i]= 1;//供煤
		if(0==sd[i])cfb_gm_state[i]=0;
		if(cfb_gm_state[i]<0)cfb_dm_num++;
	}

	//计算给粉机启停序号:SP为OPU设定停给粉机操作序号0—(nao_num-1)
	if((short)xz[xz_xh].xz[15]>=0){
		for(i=0;i<5;i++){
			j=ids[ids_xh].PointID[11]+i;
			if(type_ai==ids[ids_xh].PointType[11] && ids[ids_xh].PointID[11]>=0 && j<ai_num){
				aipoint[j].nRet=0;
				gfj_qt_nai[i]=j;   //给粉机启停序号设定的AI点
			    aipoint[j].av=0.0;
			    k=aipoint[j].nSPPacketOffset;if(k<0 || k>=sp_num){loop[iloop].wCutWarn=111;loop_call[iloop]=0;return;}
		        gfj_qt_xh[i]=SP[k];
		    }
		    if(gfj_qt_nai[i]<0){loop[iloop].wCutWarn=111;loop_call[iloop]=0;return;}
		}
	}
	
	//自动切给粉机后，禁止改变投切序号和个数
	l=0;
	for(i=0;i<nao_num;i++)if(aopoint[nao[i]].av<0.01 && auto_flag==MA[nma[i]])l++;
	if(l || cont_cp!=0){
		for(i=0;i<5;i++)gfj_qt_xh[i]=gfj_qt_xh_1[i];
	    gfj_qt_num=gfj_qt_num_1;
	}
	else gfj_qt_num=(short)xz[xz_xh].xz[15];
	if(gfj_qt_num>5)gfj_qt_num=5; 

	if(nao_num>8)k=2;
	else         k=1;
	for(i=0;i<gfj_qt_num;i++){
		for(j=i+1;j<5;j++){
			if(gfj_qt_xh[i]>=0 && gfj_qt_xh[j]>=0 && gfj_qt_xh[i]==gfj_qt_xh[j]){
				gfj_qt_xh[j]=gfj_qt_xh[i]+k;
			    if(gfj_qt_xh[j]>=nao_num)gfj_qt_xh[j]=gfj_qt_xh[j]-nao_num;
		    }
		}
	}
	
	for(i=0;i<5;i++){
		if(i<gfj_qt_num){
			if(gfj_qt_xh[i]<0)       gfj_qt_xh[i]=0;
			if(gfj_qt_xh[i]>=nao_num)gfj_qt_xh[i]=gfj_qt_xh[i]-nao_num;
		}
		else                         gfj_qt_xh[i]=-1;
	}

	for(i=0;i<5;i++){
		if(gfj_qt_nai[i]>=0){
			j=aipoint[gfj_qt_nai[i]].nSPPacketOffset;
		    SP[j]=gfj_qt_xh[i];
		}
	}

	//全部操作器MA设置AO点
	j=ids[ids_xh].PointID[17];if(type_ao != ids[ids_xh].PointType[17] || j<0 || j>=ao_num){loop[iloop].wCutWarn=117;loop_call[iloop]=0;return;}//全部操作器MA设置AO点
	nma_all_AO=aopoint[j].nMAPacketOffset;if(nma_all_AO<0 || nma_all_AO>=ma_num)          {loop[iloop].wCutWarn=117;loop_call[iloop]=0;return;}//所有AO点MA控制
	if(0==loop_call_1[iloop])MA[nma_all_AO]=manu_flag;//本控制回路初次调用，切手动并初始化


	time_ycfy=(short)max(1,xz[xz_xh].xz[16]);
	Ti0=(short)pidloop[pid_loop[0]].pid[1];if(Ti0>1000)Ti0=1000;if(Ti0<50)Ti0=50;
	wr_dy_time=max(1,xz[xz_xh].xz[3]); wr_dy_time=min(wr_dy_time,(dq_his_time-1));
	zt1_time=(short)max(1,3*pidloop[pid_loop[1]].pid[1]);
	n_cycle=(short)xz[xz_xh].xz[24];
	

	//一次风压AI点、磨煤机电流AI点、给粉机启停DO点
	for(i=0;i<nao_num;i++){
		j=ids[ids_xh].PointID[14]+i;       //一次风压AI点
		if(type_ai == ids[ids_xh].PointType[14] && ids[ids_xh].PointID[14]>=0 && j<ai_num){
			ycfy_his[i][0]=aipoint[j].av;

			//一次风压信号故障，延时一段时间后切手动
			if(aipoint[j].nRet!=0)ycfy_erro_cont[i]++;
			else                  ycfy_erro_cont[i]=0;
			
			//一次风压信号超运行上/下限，延时一段时间后降转速、切手动
			if(aipoint[j].av>aipoint[j].fRunHigh || aipoint[j].av<aipoint[j].fRunLow)ycfyg_flag[i]++;
			else                                                                     ycfyg_flag[i]=0;
			if(aipoint[j].nRet!=0)ycfyg_flag[i]=0;
			if(zhixt_df_mod)      ycfyg_flag[i]=0;//制粉系统倒风过程中解除一次风压保护
		}
		else{ycfy_erro_cont[i]=0;ycfyg_flag[i]=0;ycfy_his[i][0]=0.0;}
		ycfyg_flag[i]=(short)min((time_ycfy+1.0),ycfyg_flag[i]);//堵管计时
		ycfy_erro_cont[i]=(short)min(1000.0,ycfy_erro_cont[i]); //故障计时
		if(sf_p1_flag>0)ycfyg_flag[i]=0;                        //送风门控制风压，不判断堵管
	}
	

	
	//被控信号故障计算
	if(aipoint[ny0].nRet!=0)y0_erro_cont++;
	else                    y0_erro_cont=0;
	if(y0_erro_cont>100)    y0_erro_cont=100;
	if(aipoint[ny1].nRet!=0)y1_erro_cont++;
	else                    y1_erro_cont=0;
	if(y1_erro_cont>100)    y1_erro_cont=100;
	if(aipoint[AI_spdq].nRet!=0)spdq_erro_cont++;
	else                        spdq_erro_cont=0;
	if(spdq_erro_cont>100)      spdq_erro_cont=100;
	if(aipoint[AI_fbWR].nRet!=0)fbwr_erro_cont++;
	else                        fbwr_erro_cont=0;
	if(fbwr_erro_cont>100)fbwr_erro_cont=100;
	
    if(cont0>0)	    cont0--;
	if(cont1>0)	    cont1--;
	if(cont1_zt>0)  cont1_zt--;
	if(cont1_zt<0)  cont1_zt++;
	if(cont_wr>0)   cont_wr--;
	if(cont_wr<0)   cont_wr++;
	if(wr_gz_flag>0)wr_gz_flag--;
	if(wr_gz_flag<0)wr_gz_flag++;
	if(cont_cp>0)   cont_cp--;
	if(cont_cp<0)   cont_cp++;
	if(cont_start>0) cont_start--;
	if(cont_wr_ys>0)cont_wr_ys--;
	if(cont_wr_ys<0)cont_wr_ys++;
	if(cont1_stop>0) cont1_stop--;
	if(cont1_stop<0) cont1_stop++;
	if(cont0_stop>0) cont0_stop--;
	if(cont0_stop<0) cont0_stop++;
	if(n_low_cut_flag>0)n_low_cut_flag--;
	if(cont_p1>0)cont_p1--;
	if(cont_sp1>0)cont_sp1--;
	if(cont_sp1<0)cont_sp1++;
	if(cont_zn>0)cont_zn--;
	if(cont_zn<0)cont_zn++;
	if(cont_n_run_hl_change>0)cont_n_run_hl_change--;
	if(cfb_gmj_dm_ctrl>0)cfb_gmj_dm_ctrl--;
	if(cfb_gmj_dm_ctrl<0)cfb_gmj_dm_ctrl++;
	if(cont_set_auto>0)cont_set_auto--;

	//计算内环0输出补偿：nb0[0]_汽包压力，主汽压力模式起作用，防止振荡；nb0[1]_负荷外扰前馈，快速调节；
	fb0=0.0;
	j=loop[iloop].nb0[0];//汽包压力
	if(j>=0 && j<ai_num){
		if(ifb0_1[0]!=j)fb0_1[0]=aipoint[j].av;//初次加入前馈，无扰
		aa=aipoint[j].av-fb0_1[0];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && gf_zhuqyl_mod==gf_control_mod && aipoint[j].nRet==0 && 0==cont_wr &&
			aipoint[AI_fbWR].av>5.0 && aipoint[AI_fbWR].av<15.0 && 0==aipoint[AI_fbWR].nRet && xtnum_his[0]<1.75)fb0=fb0+aa*looppara[iloop].fb0[0];
		fb0_1[0]=aipoint[j].av;
	}
	else fb0_1[0]=0.0;
	
	//计算外环输出补偿：0-汽机调速汽门开度（负荷给定）前馈；1-减温水流量补偿，消除减温水变化对给粉机转速的影响
	for(i=0;i<2;i++){
		fb1[i]=0.0;
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
		    if(ifb1_1[i]!=j)fb1_1[i]=aipoint[j].av;//初次加入前馈，无扰
			aa=aipoint[j].av-fb1_1[i];
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.20 && aipoint[j].av>aipoint[j].fRunLow && 0==aipoint[j].nRet)fb1[i]=aa*looppara[iloop].fb1[i];
		    fb1_1[i]=aipoint[j].av;
		}
		else fb1_1[i]=0.0;
	}

	y1=aipoint[ny1].av;   //外环压力
	y0=aipoint[ny0].av;   //内环负荷

	//计算给粉机转速ao平均值
	aa=0.0;
	for(i=0;i<nao_num;i++)aa=aa+aopoint[nao[i]].av;//2017-06-07
	n_his[0]=aa/nao_num;
	
	n_top_num=0;
	for(i=0;i<nao_num;i++) if(auto_flag==MA[nma[i]] && aopoint[nao[i]].av<(1.02*aipoint[nfw[i]].fRunLow ))n_top_num--;
	for(i=0;i<nao_num;i++) if(auto_flag==MA[nma[i]] && aopoint[nao[i]].av>(0.98*aipoint[nfw[i]].fRunHigh))n_top_num++;

	//向空排汽电动门关状态（变化时给粉切手动）
	pqm_state[0]=0;k=0;
	j=ids[ids_xh].PointID[9];
	if(type_di==ids[ids_xh].PointType[9] && j>=0 && j<di_num){
		if(0==dipoint[j].nRet){pqm_state[0]=pqm_state[0]+dipoint[j].dv;k++;}
	}
	j=ids[ids_xh].PointID[15];
	if(type_di==ids[ids_xh].PointType[15] && j>=0 && j<di_num){
		if(0==dipoint[j].nRet){pqm_state[0]=pqm_state[0]+dipoint[j].dv;k++;}
	}

	pqm_state[1]=0;l=0;
	j=ids[ids_xh].PointID[10];
	if(type_di==ids[ids_xh].PointType[10] && j>=0 && j<di_num){
		if(0==dipoint[j].nRet){pqm_state[1]=pqm_state[1]+dipoint[j].dv;l++;}
	}
	j=ids[ids_xh].PointID[12];
	if(type_di==ids[ids_xh].PointType[12] && j>=0 && j<di_num){
		if(0==dipoint[j].nRet){pqm_state[1]=pqm_state[1]+dipoint[j].dv;l++;}
	}
	
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(j=0;j<300;j++)xtnum_his[j]=0.01*j;
		for(j=0;j<dq_his_time;j++){
			y0_his[j]=y0;
			y1_his[j]=y1;
			y1_aver_his[j]=y1;
		}
		if(gf_zhuqyl_mod!=gf_control_mod)SP[nsp1]=y1;//非主汽压力模式，SP1跟踪主汽压力
 	    e1_1=SP[nsp1]-y1;
	    ud1_1=0.0;
	    cont1=0;
	    sp1_1=SP[nsp1];

		if(gf_zhuqll_mod!=gf_control_mod)SP[nsp0]=y0;//压力模式，SP0跟踪主汽流量
	    e0_1=SP[nsp0]-y0;
		ud0_1=0.0;
		cont0=0;
	    sp0_1=SP[nsp0];

		for(i=0;i<nao_num;i++){
			ycfyg_flag[i]=0;
			gfj_qd_ys[i]=0;	
			ycfy_erro_cont[i]=0;
			fw_erro_cont[i]=0;
			for(j=0;j<600;j++){
				ni_his[i][j]=ni_his[i][0];
				ycfy_his[i][j]=ycfy_his[i][0];
			}
		}

		for(j=0;j<fw_his_time;j++){
			n_his[j]=n_his[0];
			n_aver_his[j]=n_his[0];
			for(i=0;i<nao_num;i++)ao_his[i][j]=ao_his[i][0];
		}

		y0_erro_cont=0;
        y1_erro_cont=0;
		fbwr_erro_cont=0;
		spdq_erro_cont=0;

	    cont_wr=0;
	    cont1_zt=0;
		cont_cp=0;
		cont_start=0;
		cont_n_low=0;
	    n_low_cut_flag=0;
		cont_n_top=0;
	    
	    cont_wr_ys=dq_his_time+5;
		cont1_stop=0;
		for(i=0;i<10;i++){
			all_ao_ma_his[i]=MA[nma_all_AO];
			zd_num_his[i]=zd_num;
		}
	    cont_wr_1=cont_wr;
	    wr_gz_flag=0;
		run_xh=-1;
		stop_xh=-1;
		cont_cp_1=cont_cp;
        cont_p1=0;	
		ctrl_n_1=ctrl_n;
		cont_zn=0;
		
		for(i=0;i<2;i++){
			ifb0_1[i]=loop[iloop].nb0[i];
		    ifb1_1[i]=loop[iloop].nb1[i];
			wr_test_1[i]=0.0;
			pqm_state_1[i]=pqm_state[i];
	    }

		//为负荷协调控制发送本炉信息
        if(DO_cp_gfj>=0 && DO_cp_gfj<do_num)SetDO(DO_cp_gfj,0);//本炉给粉机投切状态送pm_DCS
	
		i=ids[ids_xh].PointID[19];//外扰标志送OPU显示AI点类型校验
		if(type_ai == ids[ids_xh].PointType[19] && i>=0 && i<ai_num){aipoint[i].av=(float)cont_wr;aipoint[i].nRet=0;}


		for(i=0;i<5;i++)gfj_qt_xh_1[i]=gfj_qt_xh[i];
		gfj_qt_num_1=(short)xz[xz_xh].xz[15];
		cont_cp_display=-1;
	    n_top_num_1=n_top_num;

		y1_run_h_1=ai_run_h[ny1];
		y0_run_h_1=ai_run_h[ny0];
		y0_run_l_1=ai_run_l[ny0];

		for(i=0;i<nao_num;i++){
			fw_run_h_1[i]=ai_run_h[nfw[i]];
		    fw_run_l_1[i]=ai_run_l[nfw[i]];
			gml_erro_cont[i]=0;
			if(cfb_gml_cont[i]>0){cfb_gml_cont[i]=1000; cfb_gm_state[i]=1;}
			else                 {cfb_gml_cont[i]=-1000;cfb_gm_state[i]=-1;}
			cfb_gm_state_1[i]=cfb_gm_state[i];
			for(j=0;j<10;j++)sd_his[i][j]=sd[i];
			gfj_run_1[i]=gfj_run[i];
		}
        cont_n_top=0;
		cont_n_top_1=cont_n_top;

		cont_n_run_hl_change=0;
		cfb_gmj_dm_ctrl=0;
		cfb_dm_num_1=cfb_dm_num;
	    cfb_dm_flag=0;
		cont_set_auto=5;
    	con_gf_call=2;
		gf_control_mod_1=gf_control_mod;
		gf_loop_auto_1=gf_loop_auto;
		return;
	}
	
	//根据协调站发来的信息，计算本炉的控制模式
	//进入协调：调压锅炉数>=2
	l=5; k=0; 
	for(j=0;j<l;j++) if(xtnum_his[j]>1.75)k++;
	if(l==k && gf_zhuqyl_mod==gf_control_mod && auto_flag==MA[nma_all_AO])gf_control_mod=gf_mugyl_mod; 

	//退出协调：调压锅炉数<2
	l=5; k=0; 
	for(j=0;j<l;j++) if(xtnum_his[j]<1.75)k++;
	if(xtnum_his[l]>1.75 && l==k && gf_control_mod>=2 && auto_flag==MA[nma_all_AO]){gf_control_mod=gf_zhuqyl_mod;loop[iloop].wCutWarn=54;}

	//母管中调压炉数<2，自动情况下模式不可切到协调
	if(xtnum_his[0]<1.75 && gf_control_mod_1<2 && gf_control_mod>=2 && auto_flag==MA[nma_all_AO])gf_control_mod=gf_zhuqyl_mod;

	//母管中无调压炉时，协调模式下投自动，模式切到主汽压力
	if(xtnum_his[0]<0.75 && gf_control_mod>1 && manu_flag==gf_loop_auto_1 && auto_flag==MA[nma_all_AO])gf_control_mod=gf_zhuqyl_mod;
	
	//母管中2炉运行、均为主调，强制其中一个副调
	if(aipoint[AI_xtnum].av>(0.9*aipoint[AI_xtnum].fLimitHigh) && auto_flag==MA[nma_all_AO]){gf_control_mod=3;loop[iloop].wCutWarn=55;}
	
	
	aa=-10000.0;bb=10000.0;
	for(i=0;i<180;i++){
		aa=max(aa,xtnum_his[i]);
		bb=min(bb,xtnum_his[i]);
	}
	det_fhxt=aa-bb;
	if((det_fhxt<0.1 || aipoint[AI_xtnum].nRet!=0) && gf_control_mod>1){
		gf_control_mod=gf_zhuqyl_mod;
		loop[iloop].wCutWarn=50;
	}
	
	if(gf_control_mod!=1)SP[nsp1]=y1;                 //非主汽压力模式，主汽压力给定跟踪反馈
	if(gf_control_mod>1 )SP[nsp0]=aipoint[AI_spdq].av;//  母管压力模式，负荷给定来自Pm_dcs
	
	//自动模拟实验，AO到限，改变SP值，重复运行
	if(auto_test>=1){
	    aa=min(0.01,0.5*looppara[iloop].fDifferOuter);
		if(auto_test_1<1){
			for(i=0;i<nao_num;i++){
     			SetDO(DO_gfj[2*i],  1);//启动给粉机的DO通道
		        SetDO(DO_gfj[2*i+1],0);//停止给粉机的DO通道
			}
			for(i=0;i<2*nao_num;i++) if(DI_gfj[i]>=0)dipoint[DI_gfj[i]].nRet=0;//阀位返回值报警清零
			if(     n_top_num == zd_num){SP[nsp1]=aipoint[ny1].av-aa;e1=-aa;e1_1=-aa;}
		    else if(n_top_num ==-zd_num){SP[nsp1]=aipoint[ny1].av+aa;e1= aa;e1_1= aa;}
		}

        if(zd_num>0 && (short)xz[xz_xh].xz[11]!=1){
			if(     n_top_num == zd_num && n_top_num_1< zd_num){SP[nsp1]=aipoint[ny1].av-aa;e1=-aa;e1_1=-aa;}
		    else if(n_top_num ==-zd_num && n_top_num_1>-zd_num){SP[nsp1]=aipoint[ny1].av+aa;e1= aa;e1_1= aa;}
		}
	}


	
	zd_num_min=(short)max(1,xz[xz_xh].xz[18]);zd_num_min=(short)min(zd_num_min,nao_num);
	for(i=0;i<nao_num;i++){
		if(manu_flag==all_ao_ma_his[2] && auto_flag==MA[nma_all_AO] && 1==gfj_run[i] && zd_num<zd_num_min)sd[i]=auto_flag; //全投自动
        if(auto_flag==all_ao_ma_his[2] && manu_flag==MA[nma_all_AO])                                      sd[i]=manu_flag; //全切手动
		if(0==gfj_run[i] && manu_flag==sd_his[i][2] && auto_flag==sd[i]){                                 sd[i]=manu_flag; //给粉机停止，且之前为手动，自动投不上
			if(auto_test>=1)loop[iloop].wCutWarn=27;
		}
	}

	//计算压力、负荷、给粉机转速的运行上限   
	if(auto_flag==gf_loop_auto){
		ai_run_h[ny1]=max(ai_run_h[ny1],(y1_run_h_1-0.20));
		ai_run_h[ny1]=min(ai_run_h[ny1],(y1_run_h_1+0.20));

		if(gf_zhuqyl_mod==gf_control_mod)ai_run_l[ny0]=max(ai_run_l[ny0],(aipoint[ny0].fCutLow+5));//川维#5炉要求低负荷切手动，所以限制运行下限。

		if(0==con_mgyl_call){//锅炉dcs不调用母管协调回路
			ai_run_l[ny0]=max(ai_run_l[ny0],(y0_run_l_1-10));
		    ai_run_l[ny0]=min(ai_run_l[ny0],(y0_run_l_1+10));
		    ai_run_h[ny0]=max(ai_run_h[ny0],(y0_run_h_1-10));
		    ai_run_h[ny0]=min(ai_run_h[ny0],(y0_run_h_1+10));
		}
	}
	//负荷下限保安全，上限有可调节余量，>=1.15
	aa=max(1.0,xz[xz_xh].xz[8]);aa=min(2.0,aa);
	ai_run_h[ny0]=max(ai_run_h[ny0],aa*ai_run_l[ny0]);
	
	//自动时限制SP0、SP1的变化幅度
	if(auto_flag==gf_loop_auto){
		aa=pidloop[pid_loop[0]].pid[3];
		if(SP[nsp0]>(sp0_1+aa))SP[nsp0]=sp0_1+aa;
		if(SP[nsp0]<(sp0_1-aa))SP[nsp0]=sp0_1-aa;
		aa=0.2;
		if(SP[nsp1]>(sp1_1+aa))SP[nsp1]=sp1_1+aa;
		if(SP[nsp1]<(sp1_1-aa))SP[nsp1]=sp1_1-aa;
	}
	
    

	if(gf_control_mod>1)SP[nsp0]=aipoint[AI_spdq].av;
	e0=SP[nsp0]-y0;//内环偏差
	e1=SP[nsp1]-y1;//外环偏差

	//计算压力时间均值
	aa=0.0;j=dq_his_time;
	for(i=0;i<j;i++)aa=aa+y1_his[i];
	aa=aa/(float)j;
    y1_aver_his[0]=aa;
	pz_time_aver=aa;//pz的时间均值送opu记录

    //压力震荡计算
	y1_zdcs[0]=0;y1_zdcs[1]=0;j=(short)min(60,(dq_his_time-1));k=0;
	aa=0.8*xz[xz_xh].xz[5];
	for(i=j;i>0;i--){
		if(k!= 1 && y1_his[i]<(y1_aver_his[i]+aa) && y1_his[i-1]>(y1_aver_his[i-1]+aa)){y1_zdcs[1]++;k= 1;}//越上限
		if(k!=-1 && y1_his[i]>(y1_aver_his[i]-aa) && y1_his[i-1]<(y1_aver_his[i-1]-aa)){y1_zdcs[0]++;k=-1;}//越下限
	}

	//计算n时间均值:n_aver_his[i][0]
	aa=0.0;j=(short)min(n_cycle,fw_his_time);
	for(i=0;i<j;i++)aa=aa+n_his[i];
	n_aver_his[0]=aa/(float)j;
	
	//统计给粉转速10个周期内震荡次数
	n_zdcs[0]=0;n_zdcs[1]=0;j=(short)min(7*n_cycle,fw_his_time-1);k=0;
	aa=xz[xz_xh].xz[25];//振幅
	for(i=j;i>0;i--){
		if(k!= 1 && n_his[i]<(n_aver_his[i]+aa) && n_his[i-1]>(n_aver_his[i-1]+aa)){n_zdcs[1]++;k= 1;}//越上限
		if(k!=-1 && n_his[i]>(n_aver_his[i]-aa) && n_his[i-1]<(n_aver_his[i-1]-aa)){n_zdcs[0]++;k=-1;}//越下限
	}
	k=5;
	if(n_zdcs[0]>=k && n_zdcs[1]>=k && 0==cont_zn)cont_zn=3*n_cycle;

	//计算各给粉机AO在一个调节周期内的平均值
	for(i=0;i<nao_num;i++){
		ao_aver[i]=0.0;
		k=(short)min(n_cycle,(fw_his_time-1));
		for(j=0;j<k;j++)ao_aver[i]=ao_aver[i]+ao_his[i][j];
        ao_aver[i]=ao_aver[i]/(float)k;
	}
	
	//计算n上下限的变化
	det_n_run_hl=0.0;
	for(i=0;i<nao_num;i++){
		det_n_run_hl=det_n_run_hl+fabs(ai_run_h[nfw[i]]-fw_run_h_1[i])+fabs(ai_run_l[nfw[i]]-fw_run_l_1[i]);
	}
    if(det_n_run_hl>0.1)cont_n_run_hl_change=10;
			

	//计算控制回路MA
	if(zd_num>zd_num_his[1])cont_set_auto=5;
	det_ao=0.0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=20;
			}
			if(gml_erro_cont[i]>9){//给煤量信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=25;
			}
			
            //非允许投切的给粉机，阀位突变或AO-FW偏差大切手动判断，2015-10-11
			k=0;
			for(j=0;j<gfj_qt_num;j++) if(i==gfj_qt_xh[j])k++;
			for(j=0;j<10;j++)if(zd_num!=zd_num_his[j])k++;
		    if(0==k && 0==cont_n_run_hl_change && cfb_gml_cont[i]>cfb_gm_time && 0==cfb_gmj_dm_ctrl){
				if(fabs(ni_his[i][0]-ni_his[i][2])>looppara[iloop].fDifferFw){//阀位信号突变
					sd[i]=manu_flag;
			        loop[iloop].wCutWarn=21;
				}
				if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//AO-fw偏差大
					sd[i]=manu_flag;
		            loop[iloop].wCutWarn=22;
				}
			}

			if(ycfy_erro_cont[i]>20 && cfb_gml_cont[i]>cfb_gm_time && 0==cfb_gmj_dm_ctrl){//一次风压信号故障，切手动；
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=23;
			}
			else if(time_ycfy==ycfyg_flag[i]){//一次风粉堵管，降转速到下限，切手动；
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=24;
				if(1==(short)xz[xz_xh].xz[14]){
					aopoint[nao[i]].av=ai_run_l[nfw[i]];
				    det_ao=det_ao+aopoint[nao[i]].av-ai_run_l[nfw[i]];
				}
			}
			
			if((ai_run_h[nfw[i]]-ai_run_l[nfw[i]])<0.05*fabs(aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow)){//阀位运行上、下限设置错误
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=29;
			}
			
			if(1==gfj_run_1[i] && 0==dopoint[DO_gfj[2*i]].dv && 0==cont_cp){//司炉直接操作DO停给粉机，对应给粉机切手动
				sd[i]=manu_flag;
//			    loop[iloop].wCutWarn=80;
			}

			if(y0_erro_cont>4 || -56==aipoint[ny0].nRet){//内环y0故障
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=30;
				if(0==cont_set_auto)aopoint[nao[i]].av=ao_his[i][5];//2019-8-27
			}
			else if(fabs(e0)>looppara[iloop].fDifferInner){//内环e0越限
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=31;
			}
			
			if(y1_erro_cont>4 || -56==aipoint[ny1].nRet){//外环y1故障
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=40;
				if(0==cont_set_auto)aopoint[nao[i]].av=ao_his[i][5];//2019-8-27
			}
			else if(fabs(e1)>looppara[iloop].fDifferOuter){//e1越限
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=41;
			}
			
			if(gf_zhuqyl_mod==gf_control_mod){//主汽压力模式:锅炉熄火、汽机打闸
			    //锅炉、汽机事故情况下切手动	
				if(aipoint[ny0].av>(1.05*ai_run_h[ny0]) && e1>xz[xz_xh].xz[0]){//临炉熄火:负荷超上限、压力低、发生增负荷外扰，切手动
					if((y1_his[0]-y1_his[10])<-(2.0*xz[xz_xh].xz[5])){//压力快降，立即切手动
						sd[i]=manu_flag;    
				        loop[iloop].wCutWarn=42;
					}
					else if(1==cont_wr_ys){//调节能力不够，切手动
						sd[i]=manu_flag;    
				        loop[iloop].wCutWarn=43;
					}
				}
				if(aipoint[ny0].av<(0.90*ai_run_l[ny0]) && e1<-xz[xz_xh].xz[0]){//汽机打闸:负荷超下限、压力高、发生减负荷外扰，切手动
					if((y1_his[0]-y1_his[10])>(2.0*xz[xz_xh].xz[5])){//压力快升，立即切手动
						sd[i]=manu_flag;    
				        loop[iloop].wCutWarn=44;
					}
					else if(1==cont_wr_ys){             //调节能力不够，切手动
						sd[i]=manu_flag;    
				        loop[iloop].wCutWarn=45;
					}
				}
			    if(y1_zdcs[0]>=5 && y1_zdcs[1]>=5){//汽机DEH震荡，切手动
				    sd[i]=manu_flag;    
				    loop[iloop].wCutWarn=46;
				}
			    if(aipoint[ny0].av<aipoint[ny0].fCutLow){//越切换下限，切手动。川维#5炉单炉运行要求，防止熄火，2017-04-14，张川
				    sd[i]=manu_flag;    
				    loop[iloop].wCutWarn=47;
				}
			}
			
			if(gf_control_mod>1){//外扰前馈信号的特殊作用：协调站指令给粉切手动
				if(spdq_erro_cont>10){//负荷协调模式:来自Pm_dcs的负荷给定信号故障
					sd[i]=manu_flag;
	                loop[iloop].wCutWarn=51;
			    }
				else if(fbwr_erro_cont>10){//协调站发来的AI_fbwr信号故障
					sd[i]=manu_flag;    
				    loop[iloop].wCutWarn=52;
			    }
			    else if(fabs(aipoint[AI_fbWR].av)>150){//协调站利用该信号指令本炉：给粉机切手动，该值3秒内低于切换下限。
					sd[i]=manu_flag;    
				    loop[iloop].wCutWarn=53;
			    }
			}

			if(first_call_con_1<2){
				if(manu_flag==yf_loop_auto && (short)xz[xz_xh].xz[27]==1){//引风手动联锁
					sd[i]=manu_flag;
			        loop[iloop].wCutWarn=61;
				}
		        else if(manu_flag==sf_loop_auto && (short)xz[xz_xh].xz[28]==1){//送风手动联锁
					sd[i]=manu_flag;
			        loop[iloop].wCutWarn=62;
			    }
			}
            
			//向空排汽电动门(非关）打开，给粉切手动
			for(j=0;j<2;j++){
				if(0==pqm_state[j] && pqm_state_1[j]>0){
					sd[i]=manu_flag;
				    loop[iloop].wCutWarn=63+j;
				}
			}

			//CFB 断煤个数超，给粉切手动
			if(cfb_dm_num>=2){
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=77;
			}
			
			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
	}

	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i])zd_num++;
	}
    if(zd_num>=zd_num_min)gf_loop_auto=auto_flag;
	else{
		gf_loop_auto=manu_flag;
		if(auto_flag==MA[nma_all_AO] && zd_num>0 && 0==loop[iloop].wCutWarn){//人为操作减少给粉机自动个数，全部切手动
			for(i=0;i<nao_num;i++)sd[i]=manu_flag;
            loop[iloop].wCutWarn=28;
		}
//		if(gf_control_mod>1)gf_control_mod=gf_zhuqyl_mod;
	}
	//以上计算本炉给粉控制回路MA


	//母管压力自动，修正负荷运行上、下限
	if(gf_control_mod>1 && 0==con_mgyl_call && 0==spdq_erro_cont){
		aa=0.02*ai_run_h[ny0];
		aa=max(1,aa);aa=min(10,aa);
		ai_run_h[ny0]=max(ai_run_h[ny0],(aipoint[AI_spdq].av+aa));
		ai_run_l[ny0]=min(ai_run_l[ny0],(aipoint[AI_spdq].av-aa));
	}

	aa=-10000.0;bb=10000.0;
	for(j=0;j<dq_his_time;j++){
	    aa=max(aa,y1_his[j]);
	    bb=min(bb,y1_his[j]);
	}
	det_y1=aa-bb;

    //计算外扰：fbdq,cont_wr
    dy1=y1_his[0]-y1_his[wr_dy_time];
	dy0=y0_his[0]-y0_his[wr_dy_time];
	fbdq=0.0;
    if(gf_control_mod>1){//负荷协调模式下的外扰，20140925仪征
		if(aipoint[AI_fbWR].av>-150.0 && aipoint[AI_fbWR].av<150.0 && 0==aipoint[AI_fbWR].nRet){
			if(aipoint[AI_fbWR].av> 0.3*fbwr_limit)wr_gz_flag= 5;//负荷协调模式下增负荷小外扰
			if(aipoint[AI_fbWR].av<-0.3*fbwr_limit)wr_gz_flag=-5;//负荷协调模式下减负荷小外扰
			if(aipoint[AI_fbWR].av> 0.9*fbwr_limit)cont_wr= 10;  //负荷协调模式下增负荷大外扰
			if(aipoint[AI_fbWR].av<-0.9*fbwr_limit)cont_wr=-10;  //负荷协调模式下减负荷大外扰
		}
		if(cont_wr!=0){
			if(0==cont_wr_1){
				if(cont_wr>0)fbdq=aipoint[AI_fbWR].av - fbwr_limit;
				if(cont_wr<0)fbdq=aipoint[AI_fbWR].av + fbwr_limit;
			}
			else             fbdq=aipoint[AI_fbWR].av - fbdq_pm_1;
			if(cont_wr>0)fbdq=max(0.0,fbdq);
			if(cont_wr<0)fbdq=min(0.0,fbdq);
		}
		cont_sp1=0;
	}
	else{
	    aa=xz[xz_xh].xz[4]; //△dq_wr
	    bb=xz[xz_xh].xz[5]; //△Pz_wr
	    cc=xz[xz_xh].xz[6]; //cont_wr
	    if((dy0>aa && dy1<-bb) || (dy0<-aa && dy1>bb)){//外扰发生
			if(dy0>aa)cont_wr= (short)cc;//增负荷外扰
	        else      cont_wr=-(short)cc;//减负荷外扰
		}
	    if((cont_wr_1 * cont_wr)<0 || (cont_wr_1!=0 && 0==cont_wr))cont_wr_ys=3*wr_dy_time;
		if(cont_wr_ys)cont_wr=0;
	    if(cont_wr!=0){
			if(0==cont_wr_1)fbdq=dy0;                //第一次进入外扰
			else            fbdq=y0_his[0]-y0_his[1];//第二次及以后进入外扰
			if(cont_wr>0){fbdq=max(0.0,fbdq); if(e1<-xz[xz_xh].xz[0])fbdq=0.0;}//增负荷外扰,压力高，前馈取消
			if(cont_wr<0){fbdq=min(0.0,fbdq); if(e1> xz[xz_xh].xz[0])fbdq=0.0;}//减负荷外扰,压力低，前馈取消
		}
        //计算外扰跟踪
		aa=xz[xz_xh].xz[2]*xz[xz_xh].xz[4]; //△dq_wr
	    bb=xz[xz_xh].xz[2]*xz[xz_xh].xz[5]; //△Pz_wr
	    cc=xz[xz_xh].xz[2]*xz[xz_xh].xz[6]; //cont_wr
		if(dy0>aa  && dy1<-bb && e1>-xz[xz_xh].xz[0])wr_gz_flag= (short)cc;//增负荷外扰跟踪,压力不是很高//2019-3-29，安庆
		if(dy0<-aa && dy1> bb && e1< xz[xz_xh].xz[0])wr_gz_flag=-(short)cc;//减负荷外扰跟踪,压力不是很低
	}
    fbdq_pm_1=aipoint[AI_fbWR].av;
    //以上：计算外扰
		
	if(gf_zhuqll_mod==gf_control_mod){//本炉主汽流量模式，外扰发生时内环停止调节
//		if(wr_gz_flag!=0)cont0_stop=(short)max(cont0_stop,Ti0);//2019-03-25，扬子
		if(cont_wr!=0)cont0_stop=2*Ti0;
	    if(fabs(SP[nsp0]-sp0_1)>0.0001)cont0_stop=0;
		if(0==cont0_stop_1 && cont0_stop!=0){
			for(i=0;i<nao_num;i++) if(auto_flag==sd[i])aopoint[nao[i]].av=ao_his[i][wr_dy_time];
		}
	}

	if(pid_test>0){cont_wr=0;wr_gz_flag=0;fb1[0]=0.0;fb1[1]=0.0;fb0=0.0;cont_zn =-10*n_cycle;cont1_zt=-10*n_cycle;yf_fh=50.0;sf_fh=50.0;jws_fh=50.0;cont0_stop=0;cont1_stop=0;}

    //计算送引减负荷率syj_fh
	if(jws_fh>90.0 && jws_fh<115.0)cont_jws_h++;
    else                           cont_jws_h=0;
	if(cont_jws_h>10000)           cont_jws_h=10000;
	if(cont_jws_h>300)             jws_fh=max(110,jws_fh);//减温水不够用，温度略高
    syj_fh=0;
	if(1==(short)xz[xz_xh].xz[27])syj_fh=max(yf_fh,syj_fh);//引风自动联锁给粉
	if(1==(short)xz[xz_xh].xz[28])syj_fh=max(sf_fh,syj_fh);//送风自动联锁给粉
	if(syj_fh>99.0)syj_fh=max(jws_fh,syj_fh);
	if(jws_fh>115)syj_fh=max(jws_fh,syj_fh);//主汽温度超运行上限
	syj_fh=min(syj_fh,200.0); //0-100，送引减负荷，100—110，主汽温度高，120—主汽温度超上限，130—o2_state<=-3，140—炉床温度高
	syj_fh=max(-200.0,syj_fh);//<0，代表燃烧系统未投自动
  	
	//主汽压力模式暂态计算、送风跟踪
	if(gf_zhuqyl_mod==gf_control_mod){
		if((e1> xz[xz_xh].xz[0] && dy1< 0.01 && SP[nsp0]<(y0_his[0]+xz[xz_xh].xz[1]) && 0==cont1_zt && syj_fh<90)||   //压力低不升、负荷给定不大，快增负荷
	       (e1<-xz[xz_xh].xz[0] && dy1>-0.01 && SP[nsp0]>(y0_his[0]-xz[xz_xh].xz[1]) && 0==cont1_zt             )  ){ //压力高不降、负荷给定不小，快减负荷
		    cont1_zt=zt1_time;
			cont1=0;
	        e1_1=e1_1*max(xz[xz_xh].xz[21],0.0);
		    cont1_stop=0;
			cont_sp1=20;
		}
	   
		if(fabs(SP[nsp1]-sp1_1)>0.01){ //压力给定变化，送风跟踪负荷给定值
			cont1_stop=0;
		    cont_sp1=20;
	    }
	}

	//给粉对送风的前馈：
	if(cont_wr!=0)                   {cont_sfgz_gf1=0; cont_sfgz_gf2=wr_dy_time;}//负荷外扰，    送风跟踪负荷给定值的变化 
	else if(cont_sp1!=0)             {cont_sfgz_gf1=0; cont_sfgz_gf2=5;         }//主汽压力模式，送风跟踪负荷给定值的变化
	if(gf_zhuqll_mod==gf_control_mod){cont_sfgz_gf1=0; cont_sfgz_gf2=3;         }//本炉负荷模式，送风跟踪负荷给定值的变化
	
	j=(short)min(100,(dq_his_time-1));
	det_n=n_his[0]-n_his[j];
    
	//自动控制循环体    
	if(auto_flag==gf_loop_auto){ 
		if(cont1){
			display1=0;
			du1=0.0;
		}
	    else{
			display1=1;
			cont1=(short)max(1,pidloop[pid_loop[1]].pid[4]);
			if(cont_zn>0)aa=0.5;
		    else         aa=1.0;
			du1=pid(
				 aa*pidloop[pid_loop[1]].pid[0],pidloop[pid_loop[1]].pid[1],
			        pidloop[pid_loop[1]].pid[2],pidloop[pid_loop[1]].pid[3],
				    pidloop[pid_loop[1]].pid[4],pidloop[pid_loop[1]].pid[5],
			        pidloop[pid_loop[1]].pid[6],pidloop[pid_loop[1]].pid[7],
			        pidloop[pid_loop[1]].pid[8],&e1, &e1_1, &ud1_1);
		}
		du1=du1+fb1[0];//加入汽机流量前馈
        
	
		if(gf_zhuqyl_mod==gf_control_mod){
			if(du1<0 && SP[nsp0]<(y0-1) && n_top_num==-zd_num)du1=0.0;//给粉机到下限，内环给定不再降低
			if(du1>0 && SP[nsp0]>(y0+1) && n_top_num== zd_num)du1=0.0;//给粉机到上限，内环给定不再增加

			//负荷不够降压力给定值，内环负荷给定不减，2019-10-13川维
			aa=max(1.0,(0.005*ai_run_h[ny0]));
			if(SP[nsp1]<sp1_1 && e1>xz[xz_xh].xz[0] && det_y1<0.1 && 0==wr_gz_flag && SP[nsp0]>(ai_run_h[ny0]-aa)){
			    du1=max(du1,0.0);
			    cont_sp1=0;
			}

			if(cont_wr!=0 || cont_cp!=0)cont1_stop=0;
		    if(cont1_stop>0 && du1>0.0)du1=0.0;//增负荷内扰，内环给定不再增加,2012-07-20
		    if(cont1_stop<0 && du1<0.0)du1=0.0;//减负荷内扰，内环给定不再减少,2012-07-20
			SP[nsp0]=SP[nsp0]+du1;

		    if(cont_wr>0 || wr_gz_flag>0)SP[nsp0]=max(SP[nsp0],y0);//增负荷外扰， nsp0应大；
		    if(cont_wr<0 || wr_gz_flag<0)SP[nsp0]=min(SP[nsp0],y0);//减负荷外扰， nsp0应小； 

			
			if((SP[nsp0]-y0)> pidloop[pid_loop[0]].pid[3])cont1_stop= 5;//增负荷过程，内环偏差过大,外环调节停止增
			if((SP[nsp0]-y0)<-pidloop[pid_loop[0]].pid[3])cont1_stop=-5;//减负荷过程，内环偏差过大,外环调节停止减
			
            //给粉机转速到下限、压力长时间偏高，负荷给定跟踪反馈值
			if(     0==cont_wr && 0==cont_cp && n_top_num==-zd_num && e1<0.0 )cont_n_top--;//给粉机到下限且压力高
			else if(0==cont_wr && 0==cont_cp && n_top_num==zd_num  && e1>0.0) cont_n_top++;//给粉机到上限且压力低
			else                                                              cont_n_top=0;
			if(cont_n_top<-2*Ti0){//给粉机长时间到下限且压力高
				if(-2*Ti0==cont_n_top_1)cont_sfgz_gf2=-5;
				cont_n_top=-2*Ti0-1;
				cont1_stop=-(short)max(0,cont1_stop);
                SP[nsp0]=max(SP[nsp0],(y0-2.0));
				e0_1=SP[nsp0]-y0;
			}
			if(cont_n_top>2*Ti0){ //给粉机长时间到上限且压力低
				if(2*Ti0==cont_n_top_1)cont_sfgz_gf2=-5;
				cont_n_top=2*Ti0+1;
				cont1_stop=(short)min(0,cont1_stop);
                SP[nsp0]=min(SP[nsp0],(y0+2.0));
				e0_1=SP[nsp0]-y0;
			}
			
			//2014-03-31仪征：恢复负荷运行上下限作用
			aa=ai_run_h[ny0];
			bb=ai_run_l[ny0];
/* 2019-10-13川维
            if(0!=cont_wr || 0!=cont_wr_ys){//外扰期间，放宽限制
				aa=1.15*aa;
				bb=0.90*bb;
			}
*/
			SP[nsp0]=min(SP[nsp0],aa);
	        SP[nsp0]=max(SP[nsp0],bb);
		}
		    
		
		if(cont_cp<0 && 0==n_low_cut_flag && gf_zhuqyl_mod==gf_control_mod)SP[nsp0]=y0;//主汽压力模式，切给粉机，SP0跟踪负荷

		if(gf_control_mod>1)SP[nsp0]=aipoint[AI_spdq].av;
		else if(O2_state<=-3 && 1==(short)xz[xz_xh].xz[28])SP[nsp0]=min(SP[nsp0],sp0_1);//氧量过低，n不增，2019-05-25安庆                          

		e0=SP[nsp0]-y0;
		
		//内环积分限幅
		e0=max(e0,-pidloop[pid_loop[0]].pid[3]);//2011-12-18
		e0=min(e0, pidloop[pid_loop[0]].pid[3]);//2011-12-18

		//内环振荡，减小Kp0
		if(cont_zn>0)aa=0.5;
		else         aa=1.0;

		//内环自动
		if(cont0){
			display0=0;
			du0=0.0;
		}
		else{
			display0=1;
			cont0=(short)max(0,pidloop[pid_loop[0]].pid[4]);
			du0=pid(
				 aa*pidloop[pid_loop[0]].pid[0],pidloop[pid_loop[0]].pid[1],
				    pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
				    pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
				    pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
				    pidloop[pid_loop[0]].pid[8],&e0, &e0_1, &ud0_1);
		}
		
		if(gf_control_mod != gf_control_mod_1)du0=0.0;//模式转换工程中内环输出无扰
        
		fb1[1]=fb1[1]*aa*pidloop[pid_loop[0]].pid[0];//减温水变化对给粉机转速的影响

	    //给粉机到达下限计时
		if((short)xz[xz_xh].xz[11]>0){
			if(n_top_num==-zd_num && e0<-0.1 && 0==cont_wr && cont_cp>=0)cont_n_low++;
            else                                                         cont_n_low=0;
		}
		else                                                             cont_n_low=0;
		if(zhifxt_qt!=0)  cont_n_low=0;    //制粉系统启停期间，取消给粉机到下限跳功能，2017-04-08，川维#5炉但波建议，防止熄火
		if(cont_n_low>Ti0)cont_n_low=Ti0+1;


		//计算给粉机启动序号
		if(0==cont_start && cont_cp<=0){
			run_xh=-1;
			for(i=gfj_qt_num-1;i>=0;i--){
				j=gfj_qt_xh[i];
				if(0==gfj_run[j] && auto_flag==sd[j]){run_xh=j;break;}
			}
		}
		//计算给粉机停止序号
		if(cont_cp>=0){
			stop_xh=-1;
			for(i=0;i<gfj_qt_num;i++){
				j=gfj_qt_xh[i];
			    if(1==gfj_run[j] && auto_flag==sd[j]){stop_xh=j;break;}
			}
		}
		stop_num_all=0;
		for(i=0;i<nao_num;i++)if(0==gfj_run[i])stop_num_all++;//所有已经停运的给粉机个数
        if(stop_num_all>=gfj_qt_num && 0==cont_cp)stop_xh=-1;
        if(first_call_con_1){stop_xh=-1;run_xh=-1;}

		//below:给粉机投切控制计算
		if(stop_xh>=0 && y0>xz[xz_xh].xz[12] && cont_cp>=0 && O2_state<3){//停运给粉机:调压模式、负荷安全、氧量不高高
			if(aipoint[ny1].av>ai_run_h[ny1]){//主汽压力高,切给粉机
				cont_cp=-Ti0;
				cont_start=0;
		        loop[iloop].wCutWarn=71;
		        cont_cp_display=stop_xh;
			}
			else if(cont_n_low>Ti0 && 1==(short)xz[xz_xh].xz[11]){//给粉机转速到下限,停给粉机并切手动，同时提高其它给粉机转速
				cont_n_low=0;
				cont_cp=-2*Ti0;
				cont_start=0;
				n_low_cut_flag=Ti0;
		        loop[iloop].wCutWarn=72;
		        cont_cp_display=stop_xh;
				sd[stop_xh]=manu_flag;
			}
		}
		if(run_xh>=0 && cont_cp<=0 && O2_state>-3 && 0==cont_start){//投运给粉机:调压模式、氧量不低低,送引风未到限
			if(aipoint[ny1].av<(ai_run_h[ny1]-xz[xz_xh].xz[10])){//主汽压力低，投给粉机
				cont_start=(short)max(xz[xz_xh].xz[13],10);
				cont_cp=(short)max(cont_start,Ti0);
			    loop[iloop].wCutWarn=73;
		        cont_cp_display=run_xh;
			}
		}
	    //upon:给粉机投切控制
		
		if(cont_n_low>Ti0 && (short)xz[xz_xh].xz[11]>0) loop[iloop].wCutWarn=74;//给粉机转速长时间到下限,报警。

		if(cont_wr>0 && SP[nsp0]>(ai_run_h[ny0]-0.1))fbdq=0.0;//增负荷外扰，负荷过高，取消前馈，防止过负荷。
		if(cont_wr<0 && SP[nsp0]< xz[xz_xh].xz[12]  )fbdq=0.0;//减负荷外扰，负荷过低，取消前馈，防止熄火。
		
        fb0=fb0+fbdq*looppara[iloop].fb0[1];
	    du0=du0+fb0;    //加入内环前馈
		du0=du0+fb1[1]; //消除减温水扰动

		du0=du0+det_ao/(float)zd_num; //一次风赌管，切手动降转速，增加其它AO，2018-08-30，吉化1

		//协调指令给粉转速不调节
		if(0==ctrl_n)    du0=0.0;
		if(cont0_stop!=0)du0=0.0;//负荷控制模式下发生外扰，给粉机停止调节
		
		if(du0> pidloop[pid_loop[0]].pid[5])du0= pidloop[pid_loop[0]].pid[5];
		if(du0<-pidloop[pid_loop[0]].pid[5])du0=-pidloop[pid_loop[0]].pid[5];


		if((y1>ai_run_h[ny1] || e1<-1.5*xz[xz_xh].xz[0]) && du0>0.0)            du0=0.0;//主汽压力高，给粉机转速不增加
		if(e1>1.5*xz[xz_xh].xz[0] && du0<0.0 && y0<ai_run_h[ny0] && O2_state>-3)du0=0.0;//主汽压力低，给粉机转速不减少
		if(e1>xz[xz_xh].xz[0] && wr_gz_flag>0 && y0>ai_run_h[ny0] && du0<0.0)   du0=0.0;//主汽压力低、增外扰、负荷超限，n不减，2019-10-15川维

		if(cont_cp<0 && 0==n_low_cut_flag)du0=0.0;//压力高切给粉机，转速不变

		//转速变化梯度限制
		aa=xz[xz_xh].xz[22];
		if((det_n>aa && du0>0.0) || (det_n<-aa  && du0<0.0))du0=0.0;

		if(O2_state<=-3 && 1==(short)xz[xz_xh].xz[28] && du0>0)du0=0.0;//氧量过低，n不增，2019-05-25安庆

		//CFB断煤、恢复的控制：
		if(AI_gmll[0]>=0){//CFB的给煤流量测点
			if(lcwd_state>0)                   du0=min(0.0,du0);//床温高，不加煤
		    if(cfb_gmj_dm_ctrl!=0)             du0=0.0;//断煤发生及恢复过程中，停止内环调节            
		    if(1==cfb_dm_flag && gfj_run_num<3)du0=0.0;//断煤且运行给煤机数量2以下时，停止内环调节
		    for(i=0;i<nao_num;i++){
				//断煤补偿系数
	            j=aipoint[nfw[i]].nSPPacketOffset;
			    if(j>=0 && j<sp_num){
					if(2==nao_num && 0==cfb_dm_flag)SP[j]=xz[xz_xh].xz[23]*aopoint[nao[1-i]].av/max(0.001,aopoint[nao[i]].av);
				    aa=SP[j];
			    }
			    else aa=xz[xz_xh].xz[23];
			    if(1==cfb_gm_state_1[i] && -1==cfb_gm_state[i]){//断煤发生：保持本AO，增加其它AO，报警75
					cfb_gmj_dm_ctrl=-60;
				    du0=du0+aa*aopoint[nao[i]].av/max(1.0,(nao_num-cfb_dm_num));
				    loop[iloop].wCutWarn=75;
			    }
			    if(-1==cfb_gm_state_1[i] && 1==cfb_gm_state[i]){//供煤回复：保持本AO，减小其它AO，报警76
				    cfb_gmj_dm_ctrl=10;
				    du0=du0-aa*aopoint[nao[i]].av/max(1.0,(nao_num-cfb_dm_num_1));
				    loop[iloop].wCutWarn=76;
				}
			}
		}
	}
	else{ //回路手动
        SP[nsp1]=y1;
        SP[nsp0]=y0;

		display1=1;
		du1=0.0;
		e1_1=e1;
		ud1_1=0.0;
		cont1=0;

		display0=1;
		du0=0.0;
		e0_1=e0;
		ud0_1=0.0;
		cont0=0;
		
		cont_wr=0;
		cont1_zt=0;
		cont_cp=0;
		cont_start=0;
		cont1_stop=0;
		cont0_stop=0;
	    cont_wr_ys=0;
		stop_xh=-1;
		run_xh=-1;
	    wr_gz_flag=0;
		cont_n_low=0;
	    n_low_cut_flag=0;
		cont_sfgz_gf1=4;
		cont_sfgz_gf2=0;
		cont_n_top=0;
		cont_zn=0;
		cfb_gmj_dm_ctrl=0;
	}
	
	if(cont_cp!=0){cont_sfgz_gf1=10;cont_sfgz_gf2=0;} //给粉机投切，转速对送风补偿有效。2012-07-20 

	//CFB断煤标志：1——断煤，0——不断煤
	if(fabs(cfb_gmj_dm_ctrl)>2 || cfb_dm_num>0)cfb_dm_flag=1;
	else                                       cfb_dm_flag=0;

	//计算AO增量系数alfa_u0[i],与对应的运行区间成比例，投自动时刻根据xz[26]：0—不初始化AO;1—初始化AO；2—重新分配fw运行上限。
	if(zd_num>zd_num_his[1] && 2==(short)xz[xz_xh].xz[26]){
		aa=0.0;bb=0.0;
		for(i=0;i<nao_num;i++){
			if(sd[i] && 1==gfj_run[i]){
				aa=aa+aopoint[nao[i]].av;
			    bb=bb+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
			}
		}
		aa=max(1.0,aa);
	    for(i=0;i<nao_num;i++) if(sd[i] && 1==gfj_run[i])ai_run_h[nfw[i]]=ai_run_l[nfw[i]]+bb*aopoint[nao[i]].av/aa;
	}

	aa=0.0;
	for(i=0;i<nao_num;i++) if(sd[i] && 1==gfj_run[i])aa=aa+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
	aa=max(1.0,aa);
	for(i=0;i<nao_num;i++) if(sd[i] && 1==gfj_run[i])alfa_u0[i]=(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/aa;

	aa=0.0;
	for(i=0;i<nao_num;i++) if(sd[i] && 1==gfj_run[i])aa=aa+aopoint[nao[i]].av-ai_run_l[nfw[i]];
	if(auto_flag==gf_loop_auto){
		if(1==(short)xz[xz_xh].xz[26] && (det_n_run_hl>0.1 || zd_num>zd_num_his[1] || 1==cfb_gmj_dm_ctrl)){
			for(i=0;i<nao_num;i++)	if(sd[i] && 1==gfj_run[i])aopoint[nao[i]].av=ai_run_l[nfw[i]]+aa*alfa_u0[i];
		}
		if(nao_num>4){
			aa=(float)(nao_num/zd_num);
			aa=min(aa,1.3);
		}
		else aa=1.0;
		for(i=0;i<nao_num;i++)alfa_u0[i]=aa*zd_num*alfa_u0[i];

        // CFB给煤量平衡计算
		if(2==nao_num && 0==cfb_dm_flag && fabs(cfb_gml[0]-cfb_gml[1])>0.5){
			if(du0>0.0){
				if(cfb_gml[0]>cfb_gml[1]){alfa_u0[0]=0.0;alfa_u0[1]=1.0;}
				else                     {alfa_u0[0]=1.0;alfa_u0[1]=0.0;}
			}
			else{
				if(cfb_gml[0]>cfb_gml[1]){alfa_u0[0]=1.0;alfa_u0[1]=0.0;}
				else                     {alfa_u0[0]=0.0;alfa_u0[1]=1.0;}
			}
		}
		//CFB 断煤及恢复时,AO增量系数=1
		if(1==cfb_dm_flag) for(i=0;i<nao_num;i++)alfa_u0[i]=1.0;
	}

	//计算控制输出:U0[i]
	for(i=0;i<nao_num;i++){
		if(auto_test>=1){
			j=DO_gfj[2*i];
            if(auto_flag==sd[i] && 0==dopoint[j].dv)aopoint[nao[i]].av=0.0;//2019-02-20 公司模拟安庆#5炉，2019-7-03仪征DO=0，但di=1，给粉机运行，投自动后AO=0.
		}
		if(auto_flag==sd[i] && 0==first_call_con_1 && auto_flag==gf_loop_auto && 1==gfj_run[i] && cfb_gml_cont[i]>cfb_gm_time){
			aopoint[nao[i]].av=aopoint[nao[i]].av+alfa_u0[i]*du0;
            if(0==auto_test && 1==ctrl_n_1 && 0==ctrl_n)aopoint[nao[i]].av=ao_aver[i];  //停止调节，取前一个调节周期的平均值
			if(0==cfb_dm_flag){//不断煤
				aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);//运行上限限制
		        aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);//运行下限限制
			}
		}
		else{
			gfj_qd_ys[i]=0;
			ycfyg_flag[i]=0;
		}
	}

	//计算上层给粉机投切控制
	if(cont_cp_1>=-1 && cont_cp<-1 && stop_xh>=0 && stop_xh<nao_num && 0==pid_test){//跳给粉机控制
		j=2*stop_xh;
		SetDO(DO_gfj[j],  0);//启动给粉机的DO通道
	    SetDO(DO_gfj[j+1],1);//停止给粉机的DO通道
        aopoint[nao[stop_xh]].av=0.0;//2017-05-12
	}
	if(cont_cp_1<=1 && cont_cp>1 && run_xh>=0 && run_xh<nao_num && 0==pid_test){//启给粉机控制
		j=2*run_xh;
		SetDO(DO_gfj[j],  1); //启动给粉机的DO通道
	    SetDO(DO_gfj[j+1],0); //停止给粉机的DO通道
		gfj_qd_ys[run_xh]=300;//启动给粉机
	}
 	
   
	//给粉机“斜坡”启动控制
	j=(short)max(xz[xz_xh].xz[13],10);
	if(cont_start>0){
		aa=0.0;
		if(     run_xh<4) for(i=0; i<4; i++)aa=max(aa,aopoint[nao[i]].av);
		else if(run_xh<8) for(i=4; i<8; i++)aa=max(aa,aopoint[nao[i]].av);
		else if(run_xh<12)for(i=8; i<12;i++)aa=max(aa,aopoint[nao[i]].av);
		else if(run_xh<16)for(i=12;i<16;i++)aa=max(aa,aopoint[nao[i]].av);
		else if(run_xh<20)for(i=16;i<20;i++)aa=max(aa,aopoint[nao[i]].av);
		
		aopoint[nao[run_xh]].av=aa*(j-cont_start)/(j-1);//“斜坡”启动控制
		if(j==cont_start){
			for(i=0;i<nao_num;i++){
				if(auto_flag==sd[i])aopoint[nao[i]].av=aopoint[nao[i]].av-0.6*aa/(float)nao_num; //同步减小其它给粉机转速2014-03-16巴陵热电
			}
		}
	}

	//AO计算错，|ao-ao_1|过大，全部切手动，2017-07-31
	aa=0.0;
	for(i=0;i<nao_num;i++)aa=aa+aopoint[nao[i]].av-ao_his[i][0];
	aa=aa/(float)nao_num;
	if(cfb_gmj_dm_ctrl!=0)aa=0.0;
	if(auto_flag==gf_loop_auto){
       	if(fabs(aa)>looppara[iloop].fDifferFw){//AO变化过大
       		loop[iloop].wCutWarn=26;
	       	for(i=0;i<nao_num;i++){
       			aopoint[nao[i]].av=ao_his[i][0];
	     		zxq->fdao[nao[i]]=0.0;
				sd[i]=manu_flag;
			}
			zd_num=0;
			gf_loop_auto=manu_flag;
		}
	}

	for(i=0;i<nao_num;i++){
		MA[nma[i]]=sd[i];
		for(j=599;j>0;j--){
			ni_his[i][j]=ni_his[i][j-1];
			ycfy_his[i][j]=ycfy_his[i][j-1];
		}
		
		//cfb锅炉给煤机断煤状态计算
		if(cfb_gm_state_1[i]>=0 && cfb_gm_state[i]<0 && 0==gmj_dmi[i])gmj_dmi[i]=60;
		if(AI_gmll[i]>=0 && 0==sd[i])gmj_dmi[i]=0;//CFB手动，断煤信号清零
	}

	if(Ti0==n_low_cut_flag && stop_xh>=0)MA[nma[stop_xh]]=manu_flag;//给粉转速低停给粉机，同时切自动为手动。


	j=ids[ids_xh].PointID[19];//外扰标志送OPU显示AI点类型校验
	if(type_ai == ids[ids_xh].PointType[19] && j>=0 && j<ai_num){
		if(cont_wr!=0)        aipoint[j].av=(float)cont_wr;
		else if(wr_gz_flag!=0)aipoint[j].av=(float)wr_gz_flag;
		else                  aipoint[j].av=0.0;
		aipoint[j].nRet=0;
	}

	//显示准备切给粉机计时
	k=-1;
	for(i=0;i<gfj_qt_num;i++)if(gfj_qt_xh[i]==stop_xh){k=i;break;}
	if(k>=0){
		aipoint[gfj_qt_nai[k]].av=0;
	    aa=ai_run_h[ny1]-aipoint[ny1].av;
	    if(     aa<0.2*xz[xz_xh].xz[10])aipoint[gfj_qt_nai[k]].av=1;
	    else if(aa<0.5*xz[xz_xh].xz[10])aipoint[gfj_qt_nai[k]].av=2;
	    else if(aa<0.8*xz[xz_xh].xz[10])aipoint[gfj_qt_nai[k]].av=3;
	    else if(aa<1.0*xz[xz_xh].xz[10])aipoint[gfj_qt_nai[k]].av=4;
	    else if(aa<1.2*xz[xz_xh].xz[10])aipoint[gfj_qt_nai[k]].av=5;
	    else if(cont_n_low)aipoint[gfj_qt_nai[k]].av=(float)cont_n_low;
	}

	//显示正在投切的给粉机过程计时
	k=-1;
	for(i=0;i<gfj_qt_num;i++) if(gfj_qt_xh[i]==cont_cp_display){k=i;break;}
	if(cont_cp!=0 && k>=0 && k<5)aipoint[gfj_qt_nai[k]].av=(float)cont_cp;

	if(0==ctrl_n){cont_sfgz_gf1=0;cont_sfgz_gf2=0;}
	
	j=ids[ids_xh].PointID[18];//燃烧ao_aver的时间均值送opu记录
	if(type_ai==ids[ids_xh].PointType[18] && j>=0 && j<ai_num){aipoint[j].av=n_aver_his[0];aipoint[j].nRet=0;}
	
	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		ProcessValue[1][0]=e1;
		ProcessValue[1][1]=dy1;
		if(display1)ProcessValue[1][2]=du1;
		ProcessValue[1][3]=SP[nsp0];
		ProcessValue[1][4]=cont1_zt;
		ProcessValue[1][5]=cont_wr;
		ProcessValue[1][6]=cont1_stop;
		ProcessValue[1][7]=cont_zn;
		ProcessValue[1][8]=O2_state;
		ProcessValue[1][9]=n_top_num;

		ProcessValue[0][0]=e0;
		ProcessValue[0][1]=dy0;
		if(display0)ProcessValue[0][2]=du0;
		ProcessValue[0][3]=aopoint[nao[0]].av;
		ProcessValue[0][4]=cont_cp;
		ProcessValue[0][5]=wr_gz_flag;
		ProcessValue[0][6]=cont0_stop+cont_wr_ys;
		ProcessValue[0][7]=min(n_zdcs[0],n_zdcs[1]);
		ProcessValue[0][8]=fb1[1];
		ProcessValue[0][9]=det_n;
		
		j=(short)xz[xz_xh].xz[29];
        if(30==j){
			ProcessValue[0][2]=pid_test;
			ProcessValue[0][3]=cont_cp_1;
			ProcessValue[0][4]=cont_cp;
			ProcessValue[0][5]=cont_n_low;
			ProcessValue[0][6]=n_low_cut_flag;
			ProcessValue[0][7]=stop_xh;
			ProcessValue[0][8]=cont_start;
			ProcessValue[0][9]=run_xh;
		
			ProcessValue[1][7]=cont_sfgz_gf1;
			ProcessValue[1][8]=cont_sfgz_gf2;
			ProcessValue[1][9]=cont_sp1;
		}
        if(31==j){
			ProcessValue[1][6]=pqm_state[1];
			ProcessValue[1][7]=n_his[0];
			ProcessValue[1][8]=fb1[0];
			ProcessValue[1][9]=fb1[1];
			ProcessValue[0][6]=pqm_state[0];
			ProcessValue[0][7]=auto_test;
			ProcessValue[0][8]=ctrl_n;
			ProcessValue[0][9]=fb0;
		}
        if(32==j){
			if(     nao_num<10) for(i=0;i<10;i++) ProcessValue[0][i]=alfa_u0[i];
			else if(nao_num<17) for(i=0;i<8; i++){ProcessValue[0][i]=alfa_u0[i];ProcessValue[1][i]=alfa_u0[8+i]; }
			else                for(i=0;i<10;i++){ProcessValue[0][i]=alfa_u0[i];ProcessValue[1][i]=alfa_u0[10+i];}
		}
		
		if(33==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=y1_his[3*i];
				ProcessValue[0][i]=y1_aver_his[3*i];
			}
		}
		if(34==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=y1_his[3*i];
				ProcessValue[0][i]=y1_his[3*i]-y1_aver_his[3*i];
			}
			ProcessValue[1][9]=det_y1;
		}
		if(35==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=n_his[3*i];
			    ProcessValue[0][i]=n_aver_his[3*i];
			}
		}
		if(36==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=n_aver_his[3*i];
			    ProcessValue[0][i]=n_his[3*i]-n_aver_his[3*i];
			}
		}
		if(37==j){
			ProcessValue[1][0]=y1_zdcs[1];
			ProcessValue[0][0]=y1_zdcs[0];
			ProcessValue[1][1]=n_zdcs[1];
			ProcessValue[0][1]=n_zdcs[0];
		}
		if(38==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=n_his[3*i];
			    ProcessValue[0][i]=y0_his[3*i];
			}
		}
		if(391==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=DO_gfj[i];
			    ProcessValue[0][i]=DI_gfj[i];
			}
		}
		if(392==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=DO_gfj[10+i];
			    ProcessValue[0][i]=DI_gfj[10+i];
			}
		}
		if(393==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=DO_gfj[20+i];
			    ProcessValue[0][i]=DI_gfj[20+i];
			}
		}
		if(394==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=DO_gfj[30+i];
			    ProcessValue[0][i]=DI_gfj[30+i];
			}
		}
		k=j-40;//40-59
		if(k>=0 && k<nao_num){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[k][3*i];
			    ProcessValue[0][i]=ni_his[k][3*i];
			}
		}
		k=j-60;//60-79
		if(k>=0 && k<nao_num){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[k][3*i];
			}
		}
		if(80==j){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_aver[10+i];
			    ProcessValue[0][i]=ao_aver[i];
			}
		}
		if(81==j){
			for(i=0;i<5;i++)ProcessValue[0][i]=gfj_qt_xh[i];
			                ProcessValue[0][5]=stop_num_all;
			                ProcessValue[0][7]=cont_start;
		                	ProcessValue[0][8]=stop_xh;
		                 	ProcessValue[0][9]=run_xh;
		                	ProcessValue[1][8]=cont_n_run_hl_change;
		                 	ProcessValue[1][9]=gfj_qt_num;
		}
		if(82==j){
			for(i=8;i<16;i++)if(DO_gfj[2*i]>=0)ProcessValue[1][i-8]=dopoint[DO_gfj[2*i]].dv;
			for(i=0;i<8; i++)if(DO_gfj[2*i]>=0)ProcessValue[0][i]  =dopoint[DO_gfj[2*i]].dv;
			                 ProcessValue[0][8]=auto_test_1;
			                 ProcessValue[0][9]=auto_test;
		}
		if(83==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=ycfy_his[0][3*i];
			    ProcessValue[0][i]=ycfy_his[nao_num-1][3*i];
			}
		}
		if(85==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=cfb_gml_cont[i];
			    ProcessValue[0][i]=cfb_gm_state[i];
			}
			ProcessValue[1][8]=cfb_gml[1];
			ProcessValue[0][8]=cfb_gml[0];
		    ProcessValue[1][9]=cfb_dm_num;
		    ProcessValue[0][9]=cfb_gmj_dm_ctrl;
		}
		if(86==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=all_ao_ma_his[i];
			    ProcessValue[0][i]=zd_num_his[i];
			}
		}
		if(87==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=alfa_u0[10+i];
			    ProcessValue[0][i]=alfa_u0[i];
			}
		}
		if(89==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=sd_his[i][2];
			    ProcessValue[0][i]=gfj_run[i];
			}
		    ProcessValue[1][9]=zd_num;
		    ProcessValue[0][9]=gfj_run_num;
		}
 		if(90==j){
			for(i=0;i<10;i++){
			    ProcessValue[1][i]=xtnum_his[30*i];
			    ProcessValue[0][i]=0.0;
			}
			ProcessValue[1][9]=xtnum_his[299];
			ProcessValue[0][8]=det_fhxt;
			ProcessValue[0][9]=gf_control_mod;
		}
	}

	for(i=9;i>0;i--){
		all_ao_ma_his[i]=all_ao_ma_his[i-1];
		zd_num_his[i]=zd_num_his[i-1];
	}
	all_ao_ma_his[0]=MA[nma_all_AO];
    zd_num_his[0]=zd_num;

	sp0_1=SP[nsp0];
	sp1_1=SP[nsp1];
    cont_wr_1=cont_wr;
	cont_cp_1=cont_cp;
	cont0_stop_1=cont0_stop;
    ctrl_n_1=ctrl_n;
	cont_n_top_1=cont_n_top;
	
	//存储历史数据
	for(j=299;j>0;j--)xtnum_his[j]=xtnum_his[j-1];
	xtnum_his[0]=aipoint[AI_xtnum].av;

	for(j=dq_his_time-1;j>0;j--){
	    y0_his[j]=y0_his[j-1];
		y1_his[j]=y1_his[j-1];
		y1_aver_his[j]=y1_aver_his[j-1];
	}
	y0_his[0]=y0;
	y1_his[0]=y1;

	
	for(j=fw_his_time-1;j>0;j--){
		n_his[j]=n_his[j-1];
		n_aver_his[j]=n_aver_his[j-1];
		for(i=0;i<nao_num;i++)ao_his[i][j]=ao_his[i][j-1];
	}

	for(i=0;i<5;i++)gfj_qt_xh_1[i]=gfj_qt_xh[i];
	gfj_qt_num_1=gfj_qt_num;
	n_top_num_1=n_top_num;
	cfb_dm_num_1=cfb_dm_num;
		
	for(i=0;i<2;i++){
		ifb0_1[i]=loop[iloop].nb0[i];
	    ifb1_1[i]=loop[iloop].nb1[i];
	    pqm_state_1[i]=pqm_state[i];
	}

	y1_run_h_1=ai_run_h[ny1];
	y0_run_h_1=ai_run_h[ny0];
	y0_run_l_1=ai_run_l[ny0];
	for(i=0;i<nao_num;i++){
		fw_run_h_1[i]=ai_run_h[nfw[i]];
	    fw_run_l_1[i]=ai_run_l[nfw[i]];
		for(j=9;j>0;j--)sd_his[i][j]=sd_his[i][j-1];
		sd_his[i][0]=sd[i];
		cfb_gm_state_1[i]=cfb_gm_state[i];
		gfj_run_1[i]=gfj_run[i];
	}

	//以斜坡方式输出给粉控制模式，告知Pm_dcs：本炉控制模式和本给粉控制回路是否运行。2019-09-27
	if(1==gf_loop_auto)aa=(float)gf_control_mod;
	else               aa=0.0;
	if(gf_control_mod>MOD[modxh])aa=aa+0.4;
	if(aopoint[AO_mod].av>(aa+0.5))aopoint[AO_mod].av=aa;
	else                           aopoint[AO_mod].av=aopoint[AO_mod].av+0.005;
	aopoint[AO_mod].av=max(aa,aopoint[AO_mod].av);
	
	if(DO_cp_gfj>=0 && DO_cp_gfj<do_num){
		if(cont_cp<-1 && 0==n_low_cut_flag)SetDO(DO_cp_gfj,1);
	    else                               SetDO(DO_cp_gfj,0);
	}

	MOD[modxh]=gf_control_mod;
	MA[nma_all_AO]=gf_loop_auto;
	gf_control_mod_1=gf_control_mod;
	gf_loop_auto_1=MA[nma_all_AO];
    
	con_gf_call=2;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}


