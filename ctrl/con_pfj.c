/******************************** con_pfj.c **********************************/
/* 本程序通过调节排粉机入口门、温风门控制“排粉机出口压力”，并实现倒风控制。
   MOD：0——停止倒风；1——温风倒乏气，转制粉；2——乏气倒温风，停制粉。
   内环——排粉机出口压力，FUZZY0——稳态，PID0——暂态。
   nao[i]:0—排入乏气门，1—排入温风门，2—磨入混合风门，3—再循环门，4-排入冷风门，5-磨入温风总门，6-排入温风总门，7-磨入温风冷风门；
*/
#include "proj.h"
void con_pfj(const short iloop,const short nao_num)
{
	static float e0_1[2],ud0_1[2],fb0_1[2][2],fb1_1[2][2],y0_his[2][100],y0_aver_his[2][100],ao_zxhm_1[2],sp0_1[2];
	static float fw_his[2][10][fw_his_time],ao_his[2][10][fw_his_time];
	static short cont0[2],cont_zt0[2],mod_1[2],y0_erro_cont[2],fw_erro_cont[10],adjust_sp0_1[2],adjust_sp0[2];
	static short close_mhhfm[2],close_phhfm[2],cont_pffw[2],mgm_loop_mod_1[2];
	float  e0=0,de0_fz=0,dy0_zt,e1=0,du[10],fb0=0,fb1,du_tmp,aa,bb,fmsc[10],e0_zt;
	short  ny0,nsp0,ny1,nsp1,pid_loop0,fz_loop0,display0,loop_auto;
	short  sd[10],nfw[10],nma[10],nao[10],fm_top[10],AI_y0_aver,cont_fmks[10];
	short  zd_num,xz_xh,ids_xh,mod_xh,zfxt_xh,i,j,k;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;
	
	for(i=0;i<10;i++){sd[i]=0;nfw[i]=-1;nma[i]=-1;nao[i]=-1;fm_top[i]=0;cont_fmks[i]=0;du[i]=0.0;fmsc[i]=0.0;}

	//计算内、外环控制器、被控量AI点及其设定值等序号
	pid_loop0=loop[iloop].npidloop[0];              if(pid_loop0<0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//pid控制器
	fz_loop0=loop[iloop].nfzloop[0];                if(fz_loop0 <0){loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//fz控制器
	if(nao_num>8)                                                  {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数错
	nao[0]=loop[iloop].nao;          if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//排入乏气门
	ny0=loop[iloop].ny0;              if(ny0<0   || ny0>=ai_num)   {loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	ny1=loop[iloop].ny1;//排粉机出口风温           
	nsp0=aipoint[ny0].nSPPacketOffset;  if(nsp0<0  || nsp0>=sp_num)  {loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	if(ny1>=0 && ny1<ai_num)nsp1=aipoint[ny1].nSPPacketOffset;//排粉机出口风温设定值序号
	else                    nsp1=-1;
	xz_xh=loop[iloop].nxz;           if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//校正参数数组序号
	zfxt_xh=(short)xz[xz_xh].xz[0];      if(zfxt_xh<0 || zfxt_xh>1){loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;}//排粉机序号错
	ids_xh=loop[iloop].nids;        if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//校正参数数组序号
    
	mod_xh=loop[iloop].nModxh;
	if(mod_1[zfxt_xh]==msf_loop_mod[zfxt_xh] && mod_xh>=0 && mod_xh<mod_num)msf_loop_mod[zfxt_xh]=MOD[mod_xh];//乏气送粉，倒风控制

	nao[1]=ids[ids_xh].PointID[0];if(type_ao!=ids[ids_xh].PointType[0] || nao[1]<0 || nao[1]>=ao_num){loop[iloop].wCutWarn=100;loop_call[iloop]=0;return;}//排入温风门
	nao[2]=nao_zfxt[zfxt_xh][7];//磨入混合风门  ，由磨送风回路IDS引入
	nao[3]=nao_zfxt[zfxt_xh][3];//磨入再循环风门，由磨送风回路IDS引入

	AI_y0_aver=ids[ids_xh].PointID[3];if(type_ai!=ids[ids_xh].PointType[3] || AI_y0_aver<0 || AI_y0_aver>=ai_num){loop[iloop].wCutWarn=103;loop_call[iloop]=0;return;}//点错
	
	j=ids[ids_xh].PointID[5];if(type_ao==ids[ids_xh].PointType[5] && j>=0 && j<ao_num)nao[4]=j;//排入冷风门
	j=ids[ids_xh].PointID[6];if(type_ao==ids[ids_xh].PointType[6] && j>=0 && j<ao_num)nao[5]=j;//磨入温风总门
	j=ids[ids_xh].PointID[7];if(type_ao==ids[ids_xh].PointType[7] && j>=0 && j<ao_num)nao[6]=j;//排入温风总门
	j=ids[ids_xh].PointID[8];if(type_ao==ids[ids_xh].PointType[8] && j>=0 && j<ao_num)nao[7]=j;//磨入温风冷风门

	for(i=0;i<nao_num;i++){
		if(nao[i]>=0){
			nfw[i]=aopoint[nao[i]].nAIID;          if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		    nma[i]=aopoint[nao[i]].nMAPacketOffset;if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		    if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
			sd[i]=MA[nma[i]];
		
			aa=aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow;
		    if(zxq->zxqdd[nao[i]]){aopoint[nao[i]].av=aipoint[nfw[i]].av;fmsc[i]=0.030*aa;}//执行器点动，  AO跟踪阀位
		    else                  {zxq->fdao[nao[i]]=0.0;                fmsc[i]=0.001*aa;}//执行器非点动，脉冲输出清零 
		    ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+5*fmsc[i]));

		    if(aopoint[nao[i]].av<(max(aopoint[nao[i]].fLimitLow, ai_run_l[nfw[i]])+fmsc[i]))fm_top[i]=-1;//下限
		    if(aopoint[nao[i]].av>(min(aopoint[nao[i]].fLimitHigh,ai_run_h[nfw[i]])-fmsc[i]))fm_top[i]= 1;//上限
			
			if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		    else                       fw_erro_cont[i]=0;
		    if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;
		}
	}
    fm_top[2]=mrhhm_top[zfxt_xh];//磨入混合门
    fm_top[3]=zxhm_top[zfxt_xh]; //再循环门
    prfqm_top[zfxt_xh]=fm_top[0];//排入乏气门
    prwfm_top[zfxt_xh]=fm_top[1];//排入温风门

	//存储排粉机入口门AO数值，磨给煤回路用
	prkmao_his[zfxt_xh][0]=aopoint[nao[0]].av;
    
	if(cont_mmj_run[zfxt_xh]>0 && 2==msf_loop_mod[zfxt_xh])msf_loop_mod[zfxt_xh]=0;//磨煤机运行，不许乏到温操作。

	if(cont0[zfxt_xh]>0)     cont0[zfxt_xh]--;
	if(cont_zt0[zfxt_xh]>0)  cont_zt0[zfxt_xh]--;
	if(pfj_df_ys[zfxt_xh]>0)pfj_df_ys[zfxt_xh]--;
	if(close_mhhfm[zfxt_xh]>0)close_mhhfm[zfxt_xh]--;
	if(close_phhfm[zfxt_xh]>0)close_phhfm[zfxt_xh]--;
    if(cont_pffw[zfxt_xh]>0) cont_pffw[zfxt_xh]--;

	//计算内环输出补偿
	fb0=0.0;
	j=loop[iloop].nb0[0];//再循还门
	if(j>=0 && j<ai_num){
		aa=aipoint[j].av-fb0_1[zfxt_xh][0];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*0.6 && 0==aipoint[j].nRet)fb0=fb0+min(5.0,(aa*looppara[iloop].fb0[0]));
		fb0_1[zfxt_xh][0]=aipoint[j].av;
	}
	else fb0_1[zfxt_xh][0]=0.0;
	if(aopoint[nao[0]].av<5.0)fb0=0.0;//乏气门全关，再循环对排入温风门的前馈乏气门的前馈取消。
	
	j=loop[iloop].nb0[1];
	if(j>=0 && j<ai_num){
		aa=aipoint[j].av-fb0_1[zfxt_xh][1];
		if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb0=fb0+min(5.0,(aa*looppara[iloop].fb0[1]));
		fb0_1[zfxt_xh][1]=aipoint[j].av;
	}
	else fb0_1[zfxt_xh][1]=0.0;
	
	//计算外环输出补偿
	fb1=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			aa=aipoint[j].av-fb1_1[zfxt_xh][i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb && 0==aipoint[j].nRet)fb1=fb1+aa*looppara[iloop].fb1[i];
			fb1_1[zfxt_xh][i]=aipoint[j].av;
		}
		else fb1_1[zfxt_xh][i]=0.0;
	}


	//程序启动初始化
	SP[nsp0]=max(SP[nsp0],(aipoint[ny0].fRunLow+fzloop[fz_loop0].fzst[2]));
	e0=SP[nsp0]-aipoint[ny0].av;
	if(nsp1>=0)e1=SP[nsp1]-aipoint[ny1].av;
	else       e1=0.0;

	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		e0_1[zfxt_xh]=e0;
		ud0_1[zfxt_xh]=0.0;
		cont0[zfxt_xh]=1;
		cont_zt0[zfxt_xh]=0;
		pfj_df_ys[zfxt_xh]=30;
		aipoint[AI_y0_aver].av=aipoint[ny0].av;
		for(i=0;i<100;i++){
			y0_his[zfxt_xh][i]=aipoint[ny0].av;
			y0_aver_his[zfxt_xh][i]=aipoint[ny0].av;
		}
		msf_loop_mod[zfxt_xh]=0;
		mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
	    ao_zxhm_1[zfxt_xh]=aopoint[nao[3]].av;
	    sp0_1[zfxt_xh]=SP[nsp0];
	    y0_erro_cont[zfxt_xh]=0;
		close_mhhfm[zfxt_xh]=0;
		close_phhfm[zfxt_xh]=0;
		for(i=0;i<nao_num;i++){
			for(j=0;j<fw_his_time;j++){
				if(nao[i]>=0){
					fw_his[zfxt_xh][i][j]=aipoint[nfw[i]].av;
				    ao_his[zfxt_xh][i][j]=aopoint[nao[i]].av;
				}
				else{
					fw_his[zfxt_xh][i][j]=0.0;
				    ao_his[zfxt_xh][i][j]=0.0;
				}
			}

		}
		cont_pffw[zfxt_xh]=0;
		mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
	    adjust_sp0_1[zfxt_xh]=0;
		adjust_sp0[zfxt_xh]=0;
		return;
	}

    if(0==mgm_loop_mod_1[zfxt_xh] && 2==mgm_loop_mod[zfxt_xh])sd[0]=1;//一键停操作，乏气门投自动，2019-04-14，一汽#8炉

	//计算历史数据初值
	for(i=0;i<nao_num;i++){
		if(nao[i]>=0){
			fw_his[zfxt_xh][i][0]=aipoint[nfw[i]].av;
		    ao_his[zfxt_xh][i][0]=aopoint[nao[i]].av;
		}
		else{
			fw_his[zfxt_xh][i][0]=0.0;
		    ao_his[zfxt_xh][i][0]=0.0;
		}
	}
	
	for(i=0;i<nao_num;i++)du[i]=0.0;

	//统计y0、y1的故障次数
	if(aipoint[ny0].nRet!=0)y0_erro_cont[zfxt_xh]++;
	else                    y0_erro_cont[zfxt_xh]=0;
	if(y0_erro_cont[zfxt_xh]>100)y0_erro_cont[zfxt_xh]=100;

    if(fqdwf_over[zfxt_xh]>0 && 1==msf_loop_mod[zfxt_xh])msf_loop_mod[zfxt_xh]=0;//乏气倒温风没结束，不能进行温风倒乏气操作
			
    //导风控制，边界设定	
	if(mod_1[zfxt_xh]>0 && msf_loop_mod[zfxt_xh]>0)msf_loop_mod[zfxt_xh]=mod_1[zfxt_xh];//模式1与模式2之间不允许直接转换，必须经过模式0。
	if(msf_loop_mod[zfxt_xh]>0){//倒风过程中
		for(i=0;i<nao_num;i++)sd[i]=auto_flag; //倒风操作，所有风门投自动，2015-04-30公司
		if(1==msf_loop_mod[zfxt_xh]){//温风倒乏气
    		du[2]=5.0;  if(nao[2]>=0 && fm_top[2]< 1)pfj_df_ys[zfxt_xh]=10;//快开磨混合风门
    		du[5]=5.0;  if(nao[5]>=0 && fm_top[5]< 1)pfj_df_ys[zfxt_xh]=11;//快开磨温风总门
    		du[7]=-5.0; if(nao[7]>=0 && fm_top[7]>-1)pfj_df_ys[zfxt_xh]=12;//快关磨温冷风门
			aopoint[nao[0]].av=max(xz[xz_xh].xz[15],aopoint[nao[0]].av);   //倒风开始，乏气门立即越过死区，防止压力低ao_his[zfxt_xh][i][0]
		}
		if(2==msf_loop_mod[zfxt_xh]){//乏气倒温风
			du[2]=5.0;  if(nao[2]>=0 && fm_top[2]< 1)pfj_df_ys[zfxt_xh]=10;//快开磨混合风门
   		    du[6]=5.0;  if(nao[6]>=0 && fm_top[6]<1 )pfj_df_ys[zfxt_xh]=13;//快开排入温风总门
			aopoint[nao[1]].av=max(xz[xz_xh].xz[15],aopoint[nao[1]].av);   //倒风开始，温风门立即越过死区，防止压力低ao_his[zfxt_xh][i][0]
		}
	    
		for(i=0;i<nao_num;i++){//执行器卡瑟，倒风停止
			if(i<2)aa=0.7;
			else   aa=1.0; 
			if(nao[i]>=0 && i!=3){
				if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>0.7*looppara[iloop].fDifferFw)pfj_df_ys[zfxt_xh]=(short)max(pfj_df_ys[zfxt_xh],20.0);
			}
		}
	}
	else{             //倒风已经结束
		pfj_df_ys[zfxt_xh]=0;
		if(close_mhhfm[zfxt_xh]>0){//乏气倒温风结束
			du[2]=-5.0;//关磨热风总门
			du[5]=-5.0;//关磨温风总门
			du[7]=-5.0;//关磨温冷风门
		    if((nao[2]<0 || fm_top[2]<0) && (nao[3]<0 || fm_top[3]<0) && (nao[5]<0 || fm_top[5]<0) && (nao[7]<0 || fm_top[7]<0))close_mhhfm[zfxt_xh]=1;
		}
		if(close_phhfm[zfxt_xh]>0){//温风倒乏气结束
			du[4]=-5.0;//关排冷风门
		    du[6]=-5.0;//关排入温风总门
		    if((nao[4]<0 || fm_top[4]<0) && (nao[6]<0 || fm_top[6]<0))close_phhfm[zfxt_xh]=1;
		}
		if(1==close_mhhfm[zfxt_xh]){//乏气倒温风结束，排入温风门、排入冷风门保留自动，其余切手动
			for(i=2;i<nao_num;i++){
				if(i!=4)sd[i]=manu_flag;
			}
		}
		if(1==close_phhfm[zfxt_xh]){//温风倒乏气结束，排入温风门、排入冷风门保留自动，其余切手动;
			for(i=2;i<nao_num;i++){
				if(i!=3)sd[i]=manu_flag;//再循环门保留自动状态
			}
		}
	}

	//倒风结束，所有风门均切手动
	if(mod_1[zfxt_xh]>0 && 0==msf_loop_mod[zfxt_xh] && auto_flag==sd[0] && auto_flag==sd[1])for(i=0;i<nao_num;i++)sd[i]=manu_flag;
	if(mod_1[zfxt_xh]>0 && 0==msf_loop_mod[zfxt_xh])for(i=2;i<nao_num;i++)sd[i]=manu_flag;

	//磨煤机满煤（乏气门全开，压力低），紧急启动温风门控制风压
    if(aipoint[ny0].av<aipoint[ny0].fRunLow && fm_top[0]>0 && auto_flag==sd[0]){
		//排入温风门投自动，控制排出口压力
		sd[1]=auto_flag;
		if(aopoint[nao[1]].av<5.0){
			aopoint[nao[1]].av=5.0;
		    zxq->fdao[nao[1]]=zxq->fdao[nao[1]]+5.0;
		    loop[iloop].wCutWarn=61;
		}
		//排入温风总门投自动、全开
		if(nao[6]>=0){
			sd[6]=auto_flag;
		    aopoint[nao[6]].av=aipoint[nfw[6]].fRunHigh; 
	        zxq->fdao[nao[6]]=zxq->fdao[nao[6]]+10.0;
		}
	}

	//计算回路程控切手动
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && nao[i]>=0){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;
			aa=0.15*fabs(aipoint[nfw[i]].fLimitHigh-aipoint[nfw[i]].fLimitLow);
			if(i<2){
				if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
					sd[i]=manu_flag;
					if(mod_1[zfxt_xh]>0){msf_loop_mod[zfxt_xh]=0; for(j=0;j<nao_num;j++)sd[j]=0;}
				    loop[iloop].wCutWarn=20;
				}
			    else if(fabs(fw_his[zfxt_xh][i][0]-fw_his[zfxt_xh][i][1])>aa){//阀位跳变
					sd[i]=manu_flag;
					if(mod_1[zfxt_xh]>0){msf_loop_mod[zfxt_xh]=0; for(j=0;j<nao_num;j++)sd[j]=0;}
				    loop[iloop].wCutWarn=21;
				}
				else if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//|AO-FW|偏差越限
				    sd[i]=manu_flag;
					if(mod_1[zfxt_xh]>0){msf_loop_mod[zfxt_xh]=0; for(j=0;j<nao_num;j++)sd[j]=0;}
				    loop[iloop].wCutWarn=22;
			    }
			}
	
			if(y0_erro_cont[zfxt_xh]>10 || -56==aipoint[ny0].nRet){//内环y0故障
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=50;
			}
			else if(fabs(SP[nsp0]-aipoint[ny0].av)>looppara[iloop].fDifferInner){           //偏差e越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=51;
			}
			else if(aipoint[ny0].av<aipoint[ny0].fCutLow || aipoint[ny0].av>aipoint[ny0].fCutHigh){//内环y0越限
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=52;
			}

			//排粉机电流<运行下限，切手动。
			j=ids[ids_xh].PointID[4];
			if(type_ai==ids[ids_xh].PointType[4] && j>=0 && j<ai_num){
				if(aipoint[j].av<aipoint[j].fRunLow){
					sd[i]=manu_flag;
					loop[iloop].wCutWarn=53;
				}
			}

			if(auto_flag==sd[i])zd_num++;
		}
	}
	if(sd[0]+sd[1])loop_auto=auto_flag;
	else           loop_auto=manu_flag;
	
	if((sd[0]+sd[1])<2 && msf_loop_mod[zfxt_xh]>0){//倒风过程中，乏气、温风之一切手动，倒风停止。2013-07-08
		msf_loop_mod[zfxt_xh]=0;
		for(i=0;i<nao_num;i++)sd[i]=manu_flag;
	}
	
	if(msf_loop_mod[zfxt_xh]>0)for(i=0;i<nao_num;i++)zxq->zxqdd[nao[i]]=0;//倒风，非点动
    
	//一键停磨期间，降低排入口压力给定值，防止磨入口负压过高;抽粉后，倒风前，恢复原设定值。
	if(2==mgm_loop_mod[zfxt_xh]){ 
		if(0==msf_loop_mod[zfxt_xh] && rfm_top[zfxt_xh]<0 && lfm_top[zfxt_xh]>0 && mwd_state[zfxt_xh]>0 && myl_state[zfxt_xh]<-4)adjust_sp0[zfxt_xh]=1;
	    if(2==msf_loop_mod[zfxt_xh])adjust_sp0[zfxt_xh]=0; 
	}
	else adjust_sp0[zfxt_xh]=0;

	if(0==adjust_sp0_1[zfxt_xh] && 1==adjust_sp0[zfxt_xh])SP[nsp0]=SP[nsp0]+xz[xz_xh].xz[13];
	if(1==adjust_sp0_1[zfxt_xh] && 0==adjust_sp0[zfxt_xh])SP[nsp0]=SP[nsp0]-xz[xz_xh].xz[13];

	//压力给定值计算
	if(auto_flag==loop_auto && 0==auto_test){//限制变化幅度
		aa=max(0.01,xz[xz_xh].xz[8]);
	    if(SP[nsp0]>(sp0_1[zfxt_xh]+aa))SP[nsp0]=sp0_1[zfxt_xh]+aa;
	    if(SP[nsp0]<(sp0_1[zfxt_xh]-aa))SP[nsp0]=sp0_1[zfxt_xh]-aa;
	}

	e0=SP[nsp0]-aipoint[ny0].av;
	
	//自动模拟实验，AO到限，改变SP值，重复运行
	if(3==auto_test && auto_flag==loop_auto){
		aa=(fzloop[fz_loop0].fzst[0]+fzloop[fz_loop0].fzst[1])/2.0;
	    aa=min(aa,0.5*looppara[iloop].fDifferInner);
		if((1==fm_top[0] && auto_flag==sd[0]) || (1==fm_top[1] && auto_flag==sd[1])){
			SP[nsp0]=aipoint[ny0].av-aa;
			e0=-aa;
			e0_1[zfxt_xh]=-aa;
		}
		else if((-1==fm_top[0] && auto_flag==sd[0]) || (-1==fm_top[1] && auto_flag==sd[1])){
			SP[nsp0]=aipoint[ny0].av+aa;
			e0=aa;
			e0_1[zfxt_xh]=aa;
		}
		else if(fabs(e0)<aa){
			if(SP[nsp0]>aipoint[ny0].av)SP[nsp0]=SP[nsp0]+0.1*aa;
			else                        SP[nsp0]=SP[nsp0]-0.1*aa;
		}

		if(nsp1>=0 && 1==fm_top[6] && auto_flag==sd[1] && auto_flag==sd[4]){
			if(-1==fm_top[4] &&  1==fm_top[1])SP[nsp1]=aipoint[ny1].av+1.1*xz[xz_xh].xz[9];
			if( 1==fm_top[4] && -1==fm_top[1])SP[nsp1]=aipoint[ny1].av-1.1*xz[xz_xh].xz[9];
		}
	}

	e0_zt=fzloop[fz_loop0].fzst[4]+0.5*(fzloop[fz_loop0].fzst[4]-fzloop[fz_loop0].fzst[3]);
    k=10;aa=-100000.0;bb=100000.0;
	for(i=0;i<k;i++){
		aa=max(aa,y0_his[zfxt_xh][i]);
		bb=min(bb,y0_his[zfxt_xh][i]);
	}
	dy0_zt=aa-bb;
	de0_fz=-(y0_aver_his[zfxt_xh][0]-y0_aver_his[zfxt_xh][k]);

    //暂态计算：风压偏差大、风压变化快、<下限、倒风、再循环门动作
	if(fabs(e0)>e0_zt || dy0_zt>xz[xz_xh].xz[2] || msf_loop_mod[zfxt_xh]>0 || aipoint[ny0].av<aipoint[ny0].fRunLow ||	            
	   (fabs(ao_zxhm_1[zfxt_xh]-aopoint[nao[3]].av)>1.0 && aopoint[nao[0]].av>max(5.0,ai_run_l[nfw[0]]))){//再循环门动作
		if(0==cont_zt0[zfxt_xh]){
			e0_1[zfxt_xh]=e0*max(0.0,xz[xz_xh].xz[3]);
			cont0[zfxt_xh]=0;
		}
		cont_zt0[zfxt_xh]=(short)max(1,xz[xz_xh].xz[4]);
		if(0==mod_1[zfxt_xh] && msf_loop_mod[zfxt_xh]>0)e0_1[zfxt_xh]=e0;
	}
	if(1==(short)xz[xz_xh].xz[14]){msf_loop_mod[zfxt_xh]=0;cont_zt0[zfxt_xh]=2;}//PID参数整定
	if(0==cont_zt0[zfxt_xh])e0=SP[nsp0]-aipoint[AI_y0_aver].av;//稳态
	
	
	//自动控制循环体    
	if(auto_flag==loop_auto){
		if(cont0[zfxt_xh]){
			display0=0;
			du_tmp=0.0;
		}
		else{
			display0=1;
			if(cont_zt0[zfxt_xh]){//PID控制方式
				cont0[zfxt_xh]=(short)max(0,pidloop[pid_loop0].pid[4]);
			    du_tmp=pid(
			    		pidloop[pid_loop0].pid[0],pidloop[pid_loop0].pid[1],
				        pidloop[pid_loop0].pid[2],pidloop[pid_loop0].pid[3],
				        pidloop[pid_loop0].pid[4],pidloop[pid_loop0].pid[5],
				        pidloop[pid_loop0].pid[6],pidloop[pid_loop0].pid[7],
				        pidloop[pid_loop0].pid[8],&e0, &e0_1[zfxt_xh], &ud0_1[zfxt_xh]);
			}
			else{//Fuzzy 控制方式
				du_tmp=fuzzy(fz_loop0, e0, de0_fz);
				if(fabs(du_tmp)>0.00001)cont0[zfxt_xh]=(short)max(xz[xz_xh].xz[1],fzloop[fz_loop0].fzst[8]);
				else                    cont0[zfxt_xh]=1;
			}
		}
		du_tmp=du_tmp+fb0;

		if(msf_loop_mod[zfxt_xh]>0 && fabs(e0)>(0.7*e0_zt))pfj_df_ys[zfxt_xh]=(short)xz[xz_xh].xz[5];//导风暂停
		if(2==msf_loop_mod[zfxt_xh]){ //乏气倒温风：关乏AO[0]，开温AO[1]
			if(0==pfj_df_ys[zfxt_xh]){//压力稳定，倒风工作
				if(fabs(du_tmp)>xz[xz_xh].xz[6]){
					if(du_tmp>0.0)du[1]=du_tmp;
					else          du[0]=du_tmp;
				}
				else{
					aa=aopoint[nao[0]].av-ai_run_l[nfw[0]];
					if(aopoint[nao[0]].av<(0.5*xz[xz_xh].xz[15]) && aa>0.0)aa=max(aa,xz[xz_xh].xz[6]);
					else                                                   aa=xz[xz_xh].xz[6];
					du[1]=aa;
					du[0]=du_tmp-aa;
				}
			}
			else{                    //压力不稳，停止倒风
				if(du_tmp>0.0)du[1]=du_tmp;
				else          du[0]=du_tmp;
			}
			if(e0>fzloop[fz_loop0].fzst[1])du[0]=max(0.0,du[0]);//压力低，不关乏气门
			if(e0<-fzloop[fz_loop0].fzst[0] && aopoint[nao[0]].av<xz[xz_xh].xz[15])du[1]=min(0.0,du[1]);//压力高、乏到死区，不开温
		}
		else if(1==msf_loop_mod[zfxt_xh]){//温风倒乏气：关温AO[1]，开乏AO[0]
			if(0==pfj_df_ys[zfxt_xh]){    //压力稳定，倒风工作
				if(fabs(du_tmp)>xz[xz_xh].xz[6]){
					if(du_tmp>0.0)du[0]=du_tmp;
					else          du[1]=du_tmp;
				}
				else{
					aa=aopoint[nao[1]].av-ai_run_l[nfw[1]];
					if(aopoint[nao[1]].av<(0.5*xz[xz_xh].xz[15]) && aa>0.0)aa=max(aa,xz[xz_xh].xz[6]);
					else                                                   aa=xz[xz_xh].xz[6];
					du[0]=aa;
					du[1]=du_tmp-aa;
				}
			}
			else{//压力不稳，停止倒风
				if(du_tmp>0.0)du[0]=du_tmp;
				else          du[1]=du_tmp;
			}
			if(e0>fzloop[fz_loop0].fzst[1])du[1]=max(0.0,du[1]);//压力低，不关温风门
			if(e0<-fzloop[fz_loop0].fzst[0] && aopoint[nao[1]].av<xz[xz_xh].xz[15])du[0]=min(0.0,du[0]);//压力高、温到死区内，不开乏
		}
		else for(i=0;i<2;i++)du[i]=du_tmp;
		
		du[1]=du[1]*max(0.0,xz[xz_xh].xz[7]);//温风门修正
	
		//排粉机出口风温控制:计算du[1]、du[4]
	    if(nsp1>=0 && 1==fm_top[6] && auto_flag==sd[1] && auto_flag==sd[4]){
			aa=max(0.0,xz[xz_xh].xz[9]); //风温控制精度
			bb=max(0.0,xz[xz_xh].xz[10]);//风温调节步长
			if(msf_loop_mod[zfxt_xh]>0){     //倒风操作，同步调节排入温、冷风门
				du[4]=0.5*du[1];
				du[1]=0.5*du[1];
			}
			else{                   //倒风结束
				if(fabs(e1)<aa){du[4]=0.5*du[1];du[1]=0.5*du[1];}//风温偏差小，同步调节排入温、冷风门
				else{                                            //风温偏差大
					if(fabs(du[1])>0.01){
						if(e1> aa && du[1]<0.0){du[4]=du[1];du[1]=0.0;}//风温低，温风不调节，关冷风
			            if(e1<-aa && du[1]>0.0){du[4]=du[1];du[1]=0.0;}//风温高，温风不调节，开冷风
					}
					else{
						if(0==cont_pffw[zfxt_xh]){
							if(e1>aa){du[1]= bb;du[4]=-bb;}//风温低，开温风，关冷风
			                else     {du[1]=-bb;du[4]= bb;}//风温高，关温风，开冷风
			                cont_pffw[zfxt_xh]=(short)max(1.0,xz[xz_xh].xz[11]);
						}
					}
				}
			}
			du[4]=max(0.0,xz[xz_xh].xz[12])*du[4];
		}
	    else cont_pffw[zfxt_xh]=0;
		
        //风压对风门动作方向的限制	
		for(i=0;i<2;i++){
			if((e0> e0_zt || aipoint[ny0].av<aipoint[ny0].fRunLow) && du[i]<0.0)du[i]=0.0;//压力低，风门不关。
			if( e0<-e0_zt                                          && du[i]>0.0)du[i]=0.0;//压力高，风门不开。
		}
	}
	else{ //回路为手动控制状态
		display0=1;
//	    SP[nsp0]=aipoint[ny0].av;
	    if(nsp1>=0)SP[nsp1]=aipoint[ny1].av;
		e0_1[zfxt_xh]=e0;
		ud0_1[zfxt_xh]=0.0;
		cont0[zfxt_xh]=0;
		cont_zt0[zfxt_xh]=0;
		cont_pffw[zfxt_xh]=0;
	}
    
	if(fm_top[6]<1 && nsp1>=0)SP[nsp1]=aipoint[ny1].av;

	for(i=0;i<nao_num;i++){
		if(nao[i]>=0){
			if(auto_flag==sd[i] && 0==first_call_con_1){
				//计算阀门卡塞
			    k=60;
			    for(j=1;j<k+1;j++){
					aa=ao_his[zfxt_xh][i][j]-fw_his[zfxt_xh][i][j];
				    bb=fabs(fw_his[zfxt_xh][i][j]-fw_his[zfxt_xh][i][k]);
				    if(aa> 5.0 && bb<1.5)cont_fmks[i]++; //不开
			        if(aa<-5.0 && bb<1.5)cont_fmks[i]--; //不关
		        }

			    if(aopoint[nao[i]].av>(aipoint[nfw[i]].av+0.7*looppara[iloop].fDifferFw) && du[i]>0.0)du[i]=0.0;
			    if(aopoint[nao[i]].av<(aipoint[nfw[i]].av-0.7*looppara[iloop].fDifferFw) && du[i]<0.0)du[i]=0.0;

				bb=aopoint[nao[i]].av;
			    aopoint[nao[i]].av=aopoint[nao[i]].av+du[i];
				aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
				aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);
		    
			    if(zxq->zxqdd[nao[i]]){
					zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+du[i];
			        if(aipoint[nfw[i]].av<(ai_run_l[nfw[i]]+0.1) && zxq->fdao[nao[i]]<0.0)zxq->fdao[nao[i]]=0.0;
			        if(aipoint[nfw[i]].av>(ai_run_h[nfw[i]]-0.1) && zxq->fdao[nao[i]]>0.0)zxq->fdao[nao[i]]=0.0;
				    if(aipoint[nfw[i]].av>(ai_run_h[nfw[i]]+fmsc[i]))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]-0.10;//20140408仪征
				    if(aipoint[nfw[i]].av<(ai_run_l[nfw[i]]-fmsc[i]))zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+0.10;//20140408仪征
			    }

				if(i<2){
					if(k==cont_fmks[i] || -k==cont_fmks[i]){//卡塞，切手动，AO跟踪阀位
						sd[i]=manu_flag;
				        aopoint[nao[i]].av=aipoint[nfw[i]].av;
					    if(mod_1[zfxt_xh]>0){msf_loop_mod[zfxt_xh]=0; for(j=0;j<nao_num;j++)sd[j]=0;}
			            loop[iloop].wCutWarn=25;
					}
					else if(fabs(aopoint[nao[i]].av-bb)>looppara[iloop].fDifferFw){//ao错，切手动，ao保持上一步值
				        sd[i]=manu_flag;
						aopoint[nao[i]].av=bb;
					    if(mod_1[zfxt_xh]>0){msf_loop_mod[zfxt_xh]=0; for(j=0;j<nao_num;j++)sd[j]=0;}
				        loop[iloop].wCutWarn=26;
					}
			    }
			}
		    MA[nma[i]]=sd[i];
		}
	}
	

	if(2==msf_loop_mod[zfxt_xh] && fm_top[0]<0){//乏气倒温风结束
        msf_loop_mod[zfxt_xh]=0;
		fqdwf_over[zfxt_xh]=100; //用于磨送风系统切手动
		close_mhhfm[zfxt_xh]=100;//用于磨混合风门全关后切手动
		MA[nma[0]]=manu_flag;
		aopoint[nao[0]].av=ai_run_l[nfw[0]]; //全关排入口乏气门
		zxq->fdao[nao[0]]=-100;              //脉冲控制，确保全关乏气风门
		aopoint[nao[2]].av=ai_run_l[nfw[2]]; //全关磨混合风门
		zxq->fdao[nao[2]]=-100;              //脉冲控制，确保全关磨混合风门
	}
	
	if(1==msf_loop_mod[zfxt_xh] && fm_top[1]<0){//温风门倒乏气门结束
        msf_loop_mod[zfxt_xh]=0;
		wfdfq_over[zfxt_xh]=7200;//用于给煤回路的磨煤机启动
		close_phhfm[zfxt_xh]=100;//用于排混合风门全关后切手动
		MA[nma[1]]=manu_flag;
		aopoint[nao[1]].av=ai_run_l[nfw[1]];//全关排入口温风门
		zxq->fdao[nao[1]]=-100;
	}


	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		ProcessValue[1][0]=SP[nsp0]-aipoint[AI_y0_aver].av;
		ProcessValue[1][1]=de0_fz;
		ProcessValue[1][2]=zxq->fdao[nao[1]];
		if(display0)ProcessValue[1][3]=du[1];
		ProcessValue[1][4]=aopoint[nao[1]].av;
		ProcessValue[1][5]=cont_pffw[zfxt_xh];
		ProcessValue[1][6]=pfj_df_ys[zfxt_xh];
		ProcessValue[1][7]=zd_num;
		ProcessValue[1][8]=fqdwf_over[zfxt_xh];
		ProcessValue[1][9]=fb1;

		ProcessValue[0][0]=SP[nsp0]-aipoint[ny0].av;
		ProcessValue[0][1]=dy0_zt;
		ProcessValue[0][2]=zxq->fdao[nao[0]];
		if(display0)ProcessValue[0][3]=du[0];
		ProcessValue[0][4]=aopoint[nao[0]].av;
		ProcessValue[0][5]=cont0[zfxt_xh];
		ProcessValue[0][6]=cont_zt0[zfxt_xh];
		ProcessValue[0][7]=close_phhfm[zfxt_xh];//msf_loop_mod[zfxt_xh];
		ProcessValue[0][8]=close_mhhfm[zfxt_xh];
		ProcessValue[0][9]=fb0;
		
		if(1==(short)xz[xz_xh].xz[29])ProcessValue[1][0]=e1;
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nao[i];
				ProcessValue[0][i]=nfw[i];
			}
		}
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nao[i];
				ProcessValue[0][i]=nma[i];
			}
		}
		if(4==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nao[i];
				ProcessValue[0][i]=sd[i];
			}
		}
		if(5==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=nao[i];
				ProcessValue[0][i]=fm_top[i];
			}
		}
		if(6==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=y0_his[zfxt_xh][10*i];
				ProcessValue[0][i]=y0_aver_his[zfxt_xh][10*i];
			}
		}
		if(7==(short)xz[xz_xh].xz[29]){//显示磨压力控制过程值
			ProcessValue[1][0]=mgm_loop_mod[zfxt_xh];
			ProcessValue[1][1]=msf_loop_mod[zfxt_xh];
			ProcessValue[1][2]=rfm_top[zfxt_xh];
			ProcessValue[1][3]=wfm_top[zfxt_xh];
			ProcessValue[1][4]=lfm_top[zfxt_xh];
			ProcessValue[1][5]=mwd_state[zfxt_xh];
			ProcessValue[1][6]=myl_state[zfxt_xh];
			ProcessValue[1][7]=adjust_sp0_1[zfxt_xh];
			ProcessValue[1][8]=adjust_sp0[zfxt_xh];
		}
		if(9==(short)xz[xz_xh].xz[29]) for(i=0;i<10;i++)ProcessValue[1][i]=cont_fmks[i];
		j=(short)xz[xz_xh].xz[29]-11;
		if(j>=0 && j<nao_num){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_his[zfxt_xh][j][3*i];
			    ProcessValue[0][i]=fw_his[zfxt_xh][j][3*i];
			}
		}
	}
	mod_1[zfxt_xh]=msf_loop_mod[zfxt_xh];
	ao_zxhm_1[zfxt_xh]=aopoint[nao[3]].av;
	sp0_1[zfxt_xh]=SP[nsp0];
	mgm_loop_mod_1[zfxt_xh]=mgm_loop_mod[zfxt_xh];
    adjust_sp0_1[zfxt_xh]=adjust_sp0[zfxt_xh];

	//存储历史数据
	for(i=0;i<nao_num;i++){
		for(j=fw_his_time-1;j>0;j--){
		    ao_his[zfxt_xh][i][j]=ao_his[zfxt_xh][i][j-1];
			fw_his[zfxt_xh][i][j]=fw_his[zfxt_xh][i][j-1];
        }
	}
	
	for(i=99;i>0;i--){
		y0_his[zfxt_xh][i]=y0_his[zfxt_xh][i-1];
		y0_aver_his[zfxt_xh][i]=y0_aver_his[zfxt_xh][i-1];
	}
	y0_his[zfxt_xh][0]=aipoint[ny0].av;

	j=(short)min(xz[xz_xh].xz[1],99);aa=0.0;
	for(i=0;i<j;i++)aa=aa+y0_his[zfxt_xh][i];
	y0_aver_his[zfxt_xh][0]=aa/(float)j;
	aipoint[AI_y0_aver].av=y0_aver_his[zfxt_xh][0];

	if(mod_xh>=0 && mod_xh<mod_num)MOD[mod_xh]=msf_loop_mod[zfxt_xh];//乏气送粉，倒风控制模式
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];

}
// printf("\n **************SP[nsp0]=  %f ****************** \n",SP[nsp0]);//打印数据，时时监视
