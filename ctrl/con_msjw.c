/******************************** con_msjw.c ****************************************************************/
/* 本程序完成具有面式减温器（Surface type desuperheater）的给水、减温水协调自动控制；
   AO[0-2]:  0-给水门 ，  1-减温门 ，    2-中间门 ，3-副给水门；减温门与中间门共用一个MA；
   ao_top[]  ao_top[0]，  ao_top[1]，    ao_top[2]，ao_top[3] ;
   ny0[0-1]: ny0[0]-给水流量，ny1[0]-汽包水位；   ny0[1]-减温水流量，ny1[1]-主汽温度；
   内环补偿：fb0[0]-水门补偿, fb1[0]-给水量补偿； fb0[1]-减温门补偿，fb1[1]-减温水量补偿；  
   控制器：  0-给水流量     ，1-汽包水位       ，  2-减温水流量    ， 3-主汽温度；
   控制模式：0-内环，1-外环；
   前馈补偿：
*/
#include "proj.h"
void con_msjw(const short iloop,const short nao_num)
{
	static float e0_1[2],ud0_1[2],sp0_1[2],fb0_1[2];
	static float e1_1[2],ud1_1[2],sp1_1[2],fb1_1[2],sw_his[fw_his_time];
	static float ao_his[4][fw_his_time],fw_his[4][fw_his_time],fw_aver_his[4][fw_his_time];
	static short cont0[2],cont1[2],cont_zn[2],y0_erro_cont[2],y1_erro_cont[2],ifb0_1[2],ifb1_1[2],fw_erro_cont[4],cont_ao_top[4],cont_sw_zt,cont_sw_zt_1;
	
	float  e0[2],de0[2],du_gs,du_jw,fb0[2],zn_xs[2],du0[4];
	float  e1[2],de1[2],du1[2],fb1[2],aa,bb;//,cc,alfa[4];
	
	short  nao[4],nfw[4],nma[4],sd[4],ao_top[4],fw_hgh_cs[4],fw_low_cs[4],cont_ao_ks[4],det_fw_max[4];
	short  loop_auto[2],ny0[2],nsp0[2],ny1[2],nsp1[2],pid_loop[4],pid_test,fw_cycle,nsw_aver;
	short  modxh,xz_xh,ids_xh,i,j,k,l;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	//计算内、外环控制器、被控量AI点及其设定值等序号
	modxh=loop[iloop].nModxh; if(modxh<0  || modxh>=mod_num) {loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;    if(xz_xh<0  || xz_xh>=xz_num)  {loop[iloop].wCutWarn=2;loop_call[iloop]=0;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;  if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//辅助io数组序号
  
	pid_test=0;
	for(i=0;i<4;i++){
		pid_loop[i]=loop[iloop].npidloop[i];//0-给水流量，1-水位，2-减温水流量，3-汽温；
		if(pid_loop[i]<0){loop[iloop].wCutWarn=4+i;loop_call[iloop]=0;return;}//无控制器，4-7

		//PID参数整定震荡实验，取消“消振”和“暂态”功能。
	    if(pidloop[pid_loop[i]].pid[1]>9999.0)pid_test=1;
	}
	fw_cycle=(short)max(1.0,xz[xz_xh].xz[26]);

	if(nao_num!=3){loop[iloop].wCutWarn=9; loop_call[iloop]=0;return;}//AO个数错

	nao[0]=loop[iloop].nao;                                             if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//主给水门AO点
	nao[1]=ids[ids_xh].PointID[0]; if(type_ao!=ids[ids_xh].PointType[0] || nao[1]<0 || nao[1]>=ao_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//减温水门AO点
	nao[2]=ids[ids_xh].PointID[1]; if(type_ao!=ids[ids_xh].PointType[1] || nao[2]<0 || nao[2]>=ao_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//中间水门AO点
	nao[3]=ids[ids_xh].PointID[2]; if(type_ao!=ids[ids_xh].PointType[2] || nao[3]<0 || nao[3]>=ao_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//副给水门AO点
	
	
	ny1[0]=loop[iloop].ny0;                                             if(ny1[0]<0 || ny1[0]>=ai_num){loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;}//汽包水位AI点
	ny1[1]=loop[iloop].ny1;                                             if(ny1[1]<0 || ny1[1]>=ai_num){loop[iloop].wCutWarn=15;loop_call[iloop]=0;return;}//主汽温度AI点
	ny0[0]=ids[ids_xh].PointID[3]; if(type_ai!=ids[ids_xh].PointType[3] || ny0[0]<0 || ny0[0]>=ai_num){loop[iloop].wCutWarn=16;loop_call[iloop]=0;return;}//给水流量AI点
	ny0[1]=ids[ids_xh].PointID[4]; if(type_ai!=ids[ids_xh].PointType[4] || ny0[1]<0 || ny0[1]>=ai_num){loop[iloop].wCutWarn=17;loop_call[iloop]=0;return;}//减温水流量AI点
	nsw_aver=ids[ids_xh].PointID[5];if(type_ai!=ids[ids_xh].PointType[5] || nsw_aver<0 || nsw_aver>=ai_num){loop[iloop].wCutWarn=18;loop_call[iloop]=0;return;}//水位均值AI点
	for(i=0;i<2;i++){
		nsp0[i]=aipoint[ny0[i]].nSPPacketOffset;if(nsp0[i]<0 || nsp0[i]>=sp_num) {loop[iloop].wCutWarn=14+i;loop_call[iloop]=0;return;}//内环设定值数组序号
		nsp1[i]=aipoint[ny1[i]].nSPPacketOffset;if(nsp1[i]<0 || nsp1[i]>=sp_num) {loop[iloop].wCutWarn=16+i;loop_call[iloop]=0;return;}//内环设定值数组序号
		
		if(aipoint[ny0[i]].nRet!=0)y0_erro_cont[i]++;
		else                       y0_erro_cont[i]=0;
		if(y0_erro_cont[i]>100)    y0_erro_cont[i]=100;
		
		if(aipoint[ny1[i]].nRet!=0)y1_erro_cont[i]++;
		else                       y1_erro_cont[i]=0;
		if(y1_erro_cont[i]>100)    y1_erro_cont[i]=100;
	}
	
	for(i=0;i<4;i++){
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=10+i;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=10+i;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化
		sd[i]=MA[nma[i]];
		
		fw_his[i][0]=aipoint[nfw[i]].av;
		ao_his[i][0]=aopoint[nao[i]].av;

		if(aipoint[nfw[i]].nRet!=0)fw_erro_cont[i]++;
		else                       fw_erro_cont[i]=0;
		if(fw_erro_cont[i]>100)    fw_erro_cont[i]=100;
	}

	for(i=0;i<2;i++){
		if(cont0[i]>0)cont0[i]--;
		if(cont0[i]<0)cont0[i]++;
		if(cont1[i]>0)cont1[i]--;
		if(cont1[i]<0)cont1[i]++;
		if(cont_zn[i]>0)cont_zn[i]--;
		if(cont_zn[i]<0)cont_zn[i]++;
	}
	if(cont_sw_zt>0)cont_sw_zt--;
	if(cont_sw_zt<0)cont_sw_zt++;

	
	//计算偏差
	for(i=0;i<2;i++){
		e0[i]=SP[nsp0[i]]-aipoint[ny0[i]].av;
	    de0[i]=e0[i]-e0_1[i];
		
		e1[i]=SP[nsp1[i]]-aipoint[ny1[i]].av;
	    de1[i]=e1[i]-e1_1[i];
	}

	//计算内环输出补偿
	for(i=0;i<2;i++){
		fb0[i]=0.0;
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[i]!=j)aa=0.0;//初次加入前馈，无扰
			else            aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb0[i]=aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
		}
		else fb0_1[i]=0.0;
		ifb0_1[i]=j;
	    if(1==pid_test)fb0[i]=0.0;
	}
	
	//计算外环输出补偿
	for(i=0;i<2;i++){
		fb1[i]=0.0;
		j=loop[iloop].nb1[i];
		if(j>=0 && j<ai_num){
			if(ifb1_1[i]!=j)aa=0.0;//初次加入前馈，无扰
			else            aa=aipoint[j].av-fb1_1[i];
			if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*detai_fb)fb1[i]=aa*looppara[iloop].fb1[i];
			fb1_1[i]=aipoint[j].av;
		}
		else fb1_1[i]=0.0;
        ifb1_1[i]=j;
	    if(1==pid_test)fb1[i]=0.0;
	}


	//程序启动初始化
	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		//被控量初始化
		for(i=0;i<2;i++){
		    e0_1[i]=e0[i];
		    ud0_1[i]=0.0;
		    cont0[i]=1;
			y0_erro_cont[i]=0;
			sp0_1[i]=SP[nsp0[i]];

		    e1_1[i]=e1[i];
		    ud1_1[i]=0.0;
		    cont1[i]=1;
			y1_erro_cont[i]=0;
			sp1_1[i]=SP[nsp1[i]];

			cont_zn[i]=0;
			cont_sw_zt_1=cont_sw_zt;
		}

		//执行器初始化
		for(i=0;i<4;i++){
			fw_erro_cont[i]=0;
			cont_ao_top[i]=0;

			for(j=0;j<fw_his_time;j++){
				fw_his[i][j]=fw_his[i][0];
				ao_his[i][j]=ao_his[i][0];
				fw_aver_his[i][j]=fw_aver_his[i][0];
			}
		}

		for(j=0;j<fw_his_time;j++)sw_his[j]=aipoint[ny1[0]].av;
		return;
	}

	//计算水位时间平均值
	k=(short)min(xz[xz_xh].xz[5],(fw_his_time-1));if(k<1)k=1;
	aa=0.0;
	for(i=0;i<k;i++)aa=aa+sw_his[i];
	aipoint[nsw_aver].av=aa/(float)k;
	if(fabs(e1[0])>xz[xz_xh].xz[6] || fabs(sw_his[0]-sw_his[60])>xz[xz_xh].xz[7])cont_sw_zt=2*(short)pidloop[pid_loop[1]].pid[1];
	if(0==cont_sw_zt)e1[0]=SP[nsp1[0]]-aipoint[nsw_aver].av;
	if(0==cont_sw_zt_1 && cont_sw_zt!=0)e1_1[0]=e1[0];//无扰进入暂态


	//计算FW时间平均值
	k=(short)min(fw_cycle,fw_his_time);
	for(i=0;i<4;i++){
		aa=0.0;
		for(j=0;j<k;j++)aa=aa+fw_his[i][j];
		fw_aver_his[i][0]=aa/(float)k;
	}
	
	//统计阀门震荡次数
	for(i=0;i<2;i++){
		//阀门震荡幅度
		k=(short)min(3*fw_cycle,fw_his_time);
	    aa=0.0;bb=100000.0;
	    for(j=0;j<k;j++){aa=max(aa,fw_his[i][j]);bb=min(bb,fw_his[i][j]);}
	    det_fw_max[i]=aa-bb;
		
	    //阀位震荡次数
	    aa=xz[xz_xh].xz[27];
	    fw_hgh_cs[i]=0;fw_low_cs[i]=0;l=0;
		k=(short)min(10*fw_cycle,(fw_his_time-1));
	    for(j=k;j>0;j--){
		    if(l!= 1 && fw_his[i][j]<(fw_aver_his[i][j]+aa) && fw_his[i][j-1]>(fw_aver_his[i][j-1]+aa)){fw_hgh_cs[i]++;l= 1;}//越上限
		    if(l!=-1 && fw_his[i][j]>(fw_aver_his[i][j]-aa) && fw_his[i][j-1]<(fw_aver_his[i][j-1]-aa)){fw_low_cs[i]++;l=-1;}//越下限
	    }
	    //阀门消振
	    k=7;
	    if(fw_hgh_cs[i]>=k && fw_low_cs[i]>=k && 0==cont_zn[i])cont_zn[i]=  3*fw_cycle;
		if(1==pid_test)                                        cont_zn[i]=-10*fw_cycle;//内环整定PID参数震荡实验，取消“消振”功能。
	}

	
 	for(i=0;i<2;i++){
		if(cont_zn[i]>0 && 0==zhifxt_qt)zn_xs[i]=0.5;//制粉系统稳定，振荡过程中阻尼控制
	    else                            zn_xs[i]=1.0;
	}
   
	//计算回路手自动
	for(i=0;i<4;i++){
		if(sd[i]==auto_flag && 0==pid_test){
			if(fw_erro_cont[i]>10){//阀位信号AI通信连续10次返回值≠0
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(fabs(fw_his[i][2]-fw_his[i][0])>looppara[iloop].fDifferFw){//阀位信号突变
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=21;
			}
			else if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw){//|AO-FW|越限，切手动
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=22;
			}
			
			if((aipoint[nfw[i]].fRunHigh-aipoint[nfw[i]].fRunLow)<5.0){//阀位运行上限设置错误
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=29;
			}

			if(y0_erro_cont[0]>10 || -56==aipoint[ny0[0]].nRet){sd[i]=manu_flag;loop[iloop].wCutWarn=30;}//给水流量信号故障
			else if(fabs(e0[0])>xz[xz_xh].xz[0])               {sd[i]=manu_flag;loop[iloop].wCutWarn=31;}//给水流量偏差越限
			if(y1_erro_cont[0]>10 || -56==aipoint[ny1[0]].nRet){sd[i]=manu_flag;loop[iloop].wCutWarn=40;}//水位信号故障
			else if(fabs(e1[0])>looppara[iloop].fDifferInner)  {sd[i]=manu_flag;loop[iloop].wCutWarn=41;}//水位偏差越限
			
			if(1==i || 2==i){//减温门、中间门
				if(y0_erro_cont[1]>10 || -56==aipoint[ny0[1]].nRet){sd[i]=manu_flag;loop[iloop].wCutWarn=32;}//减温水流量信号故障
			    else if(fabs(e0[1])>xz[xz_xh].xz[1])               {sd[i]=manu_flag;loop[iloop].wCutWarn=33;}//减温水流量偏差越限
			    if(y1_erro_cont[1]>10 || -56==aipoint[ny1[1]].nRet){sd[i]=manu_flag;loop[iloop].wCutWarn=42;}//温度信号故障
			    else if(fabs(e1[1])>looppara[iloop].fDifferOuter)  {sd[i]=manu_flag;loop[iloop].wCutWarn=43;}//温度偏差越限
			}
		}
	}
	
	//回路自动计算:0——给水；1——减温水
	for(i=0;i<2;i++){
		if(auto_flag==sd[i])loop_auto[i]=auto_flag;
	    else                loop_auto[i]=manu_flag;
		if(manu_flag==loop_auto[i] && auto_flag==sd[i+1] && 1==(short)xz[xz_xh].xz[27+i]){//"给水——减温"、"减温——中间门"联锁切手动
			sd[i+1]=manu_flag;
			loop[iloop].wCutWarn=50;
		}
	}
	if(0==(sd[0]+sd[1]) && auto_flag==sd[2])loop_auto[0]=auto_flag;
	
    //门到限计算
	for(i=0;i<4;i++){
		ao_top[i]=0;
		if(auto_flag==sd[i]){
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].fRunLow +0.5))ao_top[i]=-1;
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].fRunHigh-0.5))ao_top[i]= 1;
		}
		if(ao_top[i]!=0)cont_ao_top[i]++;
		else            cont_ao_top[i]=0;
		if(cont_ao_top[i]>9000)cont_ao_top[i]=9000;
	}
	
	//自动模拟实验，AO到限，改变SP值，重复运行
	if(1==(short)xz[xz_xh].xz[26] && auto_test>=1){
		//温度回路到限
        aa=-2.5;k=(short)pidloop[pid_loop[2]].pid[1];
    	if(ao_top[1]>0 && ao_top[2]<0 && cont_ao_top[1]>k && cont_ao_top[2]>k){SP[nsp1[1]]=aipoint[ny1[1]].av-aa;e1[1]=-aa;e1_1[1]=-aa;}
   	    if(ao_top[1]<0 && ao_top[2]>0 && cont_ao_top[1]>k && cont_ao_top[2]>k){SP[nsp1[1]]=aipoint[ny1[1]].av+aa;e1[1]= aa;e1_1[1]= aa;}
        
		//水位回路到限
		bb=5.0;k=(short)pidloop[pid_loop[0]].pid[1];
    	if(ao_top[2]>0 && ao_top[0]>0 && cont_ao_top[2]>k && cont_ao_top[0]>k){
			               SP[nsp1[0]]=aipoint[ny1[0]].av-bb;e1[0]=-bb;e1_1[0]=-bb;
			if(ao_top[1]<0)SP[nsp1[1]]=aipoint[ny1[1]].av+aa;e1[1]= aa;e1_1[1]= aa;
		}
    	if(ao_top[2]<0 && ao_top[0]<0 && cont_ao_top[2]>k && cont_ao_top[0]>k){
			               SP[nsp1[0]]=aipoint[ny1[0]].av+bb;e1[0]= bb;e1_1[0]= bb;
			if(ao_top[1]>0)SP[nsp1[1]]=aipoint[ny1[1]].av-aa;e1[1]=-aa;e1_1[1]=-aa;
		}
	}
	
	//给水自动
	for(i=0;i<4;i++)du0[i]=0.0;du_gs=0.0;du_jw=0.0;
	if(auto_flag==loop_auto[0]){
		if(0==cont1[0]){
			cont1[0]=(short)max(1,pidloop[pid_loop[1]].pid[4]);
			du1[0]=pid(pidloop[pid_loop[1]].pid[0],pidloop[pid_loop[1]].pid[1],
		               pidloop[pid_loop[1]].pid[2],pidloop[pid_loop[1]].pid[3],
			           pidloop[pid_loop[1]].pid[4],pidloop[pid_loop[1]].pid[5],
		               pidloop[pid_loop[1]].pid[6],pidloop[pid_loop[1]].pid[7],
		               pidloop[pid_loop[1]].pid[8],&e1[0], &e1_1[0], &ud1_1[0]);
		}
	    du1[0]=du1[0]+fb1[0];

	    //内环偏差过大，限制SP[nsp0]变化，防止内环振荡
	    aa=min(0.5*xz[xz_xh].xz[0],pidloop[pid_loop[0]].pid[3]);
	    if(SP[nsp0[0]]>(aipoint[ny0[0]].av+aa) && du1[0]>0.0)du1[0]=0.0;
	    if(SP[nsp0[0]]<(aipoint[ny0[0]].av-aa) && du1[0]<0.0)du1[0]=0.0;
		
	    SP[nsp0[0]]=SP[nsp0[0]]+du1[0];

	    SP[nsp0[0]]=min(SP[nsp0[0]],aipoint[ny0[0]].fRunHigh);
        SP[nsp0[0]]=max(SP[nsp0[0]],aipoint[ny0[0]].fRunLow);
		
	    //内环自动
	    e0[0]=SP[nsp0[0]]-aipoint[ny0[0]].av;
	    if(0==cont0[0]){
		    cont0[0]=(short)max(1,pidloop[pid_loop[0]].pid[4]);
		    du_gs=pid(zn_xs[0]*pidloop[pid_loop[0]].pid[0],pidloop[pid_loop[0]].pid[1],
		                       pidloop[pid_loop[0]].pid[2],pidloop[pid_loop[0]].pid[3],
		                       pidloop[pid_loop[0]].pid[4],pidloop[pid_loop[0]].pid[5],
		                       pidloop[pid_loop[0]].pid[6],pidloop[pid_loop[0]].pid[7],
		                       pidloop[pid_loop[0]].pid[8],&e0[0], &e0_1[0], &ud0_1[0]);
	    }
	    du_gs=du_gs+fb0[0];
    }
    else{//手动
        if(out_loop_control==MOD[modxh])SP[nsp0[0]]=aipoint[ny0[0]].av;
	    else                            SP[nsp1[0]]=aipoint[ny1[0]].av;
	    e0_1[0]=e0[0];
	    ud0_1[0]=0.0;
	    cont0[0]=0;
	
		e1_1[0]=e1[0];
		ud1_1[0]=0.0;
	    cont1[0]=0;
	    cont_zn[0]=-10*fw_cycle;
	}

	//减温水自动
	if(auto_flag==loop_auto[1]){
		if(!cont1[1]){
			cont1[1]=(short)max(1,pidloop[pid_loop[3]].pid[4]);
			du1[1]=pid(pidloop[pid_loop[3]].pid[0],pidloop[pid_loop[3]].pid[1],
		               pidloop[pid_loop[3]].pid[2],pidloop[pid_loop[3]].pid[3],
			           pidloop[pid_loop[3]].pid[4],pidloop[pid_loop[3]].pid[5],
		               pidloop[pid_loop[3]].pid[6],pidloop[pid_loop[3]].pid[7],
		               pidloop[pid_loop[3]].pid[8],&e1[1], &e1_1[1], &ud1_1[1]);
		}
	    du1[1]=du1[1]+fb1[1];

	    //内环偏差过大，限制SP[nsp0]变化，防止内环振荡
	    aa=min(0.5*xz[xz_xh].xz[0],pidloop[pid_loop[2]].pid[3]);
	    if(SP[nsp0[1]]>(aipoint[ny0[1]].av+aa) && du1[1]>0.0)du1[1]=0.0;
	    if(SP[nsp0[1]]<(aipoint[ny0[1]].av-aa) && du1[1]<0.0)du1[1]=0.0;
		
	    SP[nsp0[1]]=SP[nsp0[1]]+du1[1];

		//减门全开、中门全关、温度由高于SP1到低变化时,内环给定瞬间跟踪，以便快速调节。
		if(ao_top[1]>0 && ao_top[2]<0 && e1_1[1]<0 && e1[1]>0){SP[nsp0[1]]=aipoint[ny0[1]].av; e0_1[1]=0.0;}

	    SP[nsp0[1]]=min(SP[nsp0[1]],aipoint[ny0[1]].fRunHigh);
        SP[nsp0[1]]=max(SP[nsp0[1]],aipoint[ny0[1]].fRunLow);
		
	    //内环自动
	    e0[1]=SP[nsp0[1]]-aipoint[ny0[1]].av;
	    du0[1]=0.0;
	    if(!cont0[1]){
		    cont0[1]=(short)max(1,pidloop[pid_loop[2]].pid[4]);
		    du_jw=pid(zn_xs[1]*pidloop[pid_loop[2]].pid[0],pidloop[pid_loop[2]].pid[1],
		                       pidloop[pid_loop[2]].pid[2],pidloop[pid_loop[2]].pid[3],
		                       pidloop[pid_loop[2]].pid[4],pidloop[pid_loop[2]].pid[5],
		                       pidloop[pid_loop[2]].pid[6],pidloop[pid_loop[2]].pid[7],
		                       pidloop[pid_loop[2]].pid[8],&e0[1], &e0_1[1], &ud0_1[1]);
	    }
	    du_jw=du_jw+fb0[1];
    }
    else{//手动
        if(out_loop_control==MOD[modxh])SP[nsp0[1]]=aipoint[ny0[1]].av;
	    else                            SP[nsp1[1]]=aipoint[ny1[1]].av;
	    e0_1[1]=e0[1];
	    ud0_1[1]=0.0;
	    cont0[1]=0;
	
		e1_1[1]=e1[1];
	    ud1_1[1]=0.0;
	    cont1[1]=0;
	    cont_zn[1]=-10*fw_cycle;
	}

 	//给水门、减温水门、中间门协调——方案1：中间门+减温门配合控制给水流量和减温水流量，只有当调整不过来时，主给水门参与调节。
	for(i=0;i<3;i++)du0[i]=0.0;
	if(auto_flag==sd[0])du0[0]=du_gs;
	if(auto_flag==sd[2])du0[2]=du_gs;
	if(auto_flag==sd[1])du0[1]=du_jw;
	
	if(2==(sd[0]+sd[2]) && 0==sd[1]){//给水门、中间门投自动，减温门手动：先中间门，后给水门
		for(i=0;i<3;i++)du0[i]=0.0;
		du0[2]=du_gs;
		if(ao_top[2]>0 && du_gs>0)du0[0]=du_gs;
		if(ao_top[2]<0 && du_gs<0)du0[0]=du_gs;
	}
	
	if(2==(sd[1]+sd[2]) && 0==sd[0]){//减温门、中间门投自动，给水门手动
		for(i=0;i<3;i++)du0[i]=0.0;
		if(0==ao_top[1] && 0==ao_top[2]){
			du0[1]=du_jw;
	        du0[2]=-du_jw;
		}
	}

	if(3==(sd[0]+sd[1]+sd[2])){//0-给水、1-减温、2-中间
		for(i=0;i<3;i++)du0[i]=0.0;
		//减温门控制
		du0[1]=du_jw;
//		if(ao_top[2]<0)     du0[1]=min(0,du0[1]);//中门全关，减门不开——错，温度高水位高时，减门不开，李延松20180104晚发现
//      else if(ao_top[1]>0)du0[0]=max(0,du0[1]);//减门全开，开给水门
        
		if(ao_top[1]>0 && ao_top[2]>-1)du0[0]=max(0,du0[1]);//减门全开、中门可关，开给水门——20180105修改
        
		if(ao_top[1]>0 && du0[1]>0)du0[1]=0.0;   //减门全开，减门不开 
        if(ao_top[1]<0 && du0[1]<0)du0[1]=0.0;   //减门全关，减门不关
        
		if(ao_top[0]>0 && du0[0]>0)du0[0]=0.0;   //给水门全开，给水门不开 

		//中间门控制
        du0[2]=du_gs - du0[1] - du0[0];
        if(ao_top[2]>0)    du0[0]=max(0,du0[2]); //中门全开，开给水门
		if(ao_top[2]<0){                         //中门全关
			if(ao_top[1]<1)du0[0]=min(0,du0[2]); //减门可开，关给水门
			else{                                //减门全开
				if(e1[0]<0.0 && du_gs<0 && du_jw>0 && aipoint[ny1[1]].av<aipoint[ny1[1]].fRunHigh)du0[0]=du_gs;//水位高、温度不高，关水门
			}
        }
		if(ao_top[2]>0 && du0[2]>0)du0[2]=0.0;   //中门全开，中门不开
        if(ao_top[2]<0 && du0[2]<0)du0[2]=0.0;   //中门全关，中门不关
	}

	//相对于给水门大小，修正减温门、中间门的AO增量
	for(i=0;i<2;i++)du0[i+1]=du0[i+1]*xz[xz_xh].xz[2+i];

	//计算AO输出、限幅及保护
	for(i=0;i<3;i++){
		if(auto_flag==sd[i] && 0==first_call_con_1){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].av+0.7*looppara[iloop].fDifferFw) && du0[i]>0.0)du0[i]=0.0;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].av-0.7*looppara[iloop].fDifferFw) && du0[i]<0.0)du0[i]=0.0;
			
			aopoint[nao[i]].av=aopoint[nao[i]].av+du0[i];
			aopoint[nao[i]].av=max(aopoint[nao[i]].av,aipoint[nfw[i]].fRunLow);
			aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].fRunHigh);
		}

		//AO保护切手动：AO算错、卡塞
		cont_ao_ks[i]=0;
		if(auto_flag==sd[i] && 0==first_call_con_1 && 0==pid_test){
			//计算阀门卡塞:60秒内AO-FW的偏差单向超过死区，但阀位一直保持不动
			k=(short)min(61,(fw_his_time-1));
			for(j=0;j<k;j++){
				if((ao_his[i][j]-fw_his[i][j])> 5.0 && fabs(fw_his[i][j]-fw_his[i][k])<1.5)cont_ao_ks[i]++; //开卡塞计时
			    if((ao_his[i][j]-fw_his[i][j])<-5.0 && fabs(fw_his[i][j]-fw_his[i][k])<1.5)cont_ao_ks[i]--; //关卡塞计时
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
		}
		MA[nma[i]]=sd[i];
	}

	//减温门死区处理
	if(auto_flag==sd[1] && 0==first_call_con_1){
		if(e1[1]>2.0 && de1[1]> 0.001 && SP[nsp0[1]]<-0.1 && aopoint[nao[1]].av<xz[xz_xh].xz[4])aopoint[nao[1]].av=0.0;
		if(             de1[1]<-0.001 && SP[nsp0[1]]> 0.1)aopoint[nao[1]].av=max(aopoint[nao[1]].av,xz[xz_xh].xz[4]);
	}


	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		for(i=0;i<2;i++){for(j=0;j<10;j++)ProcessValue[i][j]=0.0;}
		ProcessValue[1][0]=e1[1];
	    ProcessValue[1][1]=de1[1];
		ProcessValue[1][2]=du1[1];
		ProcessValue[1][3]=SP[nsp0[1]];
		ProcessValue[1][4]=e0[1];
	    ProcessValue[1][5]=de0[1];
		ProcessValue[1][6]=du_jw;
		ProcessValue[1][7]=du0[1];
		ProcessValue[1][8]=du0[2];
		ProcessValue[1][9]=cont_sw_zt;//fb1[1];
		
		ProcessValue[0][0]=e1[0];
	    ProcessValue[0][1]=sw_his[0]-sw_his[60];//de1[0];
		ProcessValue[0][2]=du1[0];
		ProcessValue[0][3]=SP[nsp0[0]];
		ProcessValue[0][4]=e0[0];
	    ProcessValue[0][5]=de0[0];
		ProcessValue[0][6]=du_gs;
		ProcessValue[0][7]=du0[0];
		ProcessValue[0][8]=fabs(ao_top[0])+fabs(ao_top[1])+fabs(ao_top[2]);
		ProcessValue[0][9]=fb1[0];

		//显示阀位历史数据
		k=(short)xz[xz_xh].xz[29]-1;
		if(k>=0 && k<4){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=ao_his[k][3*i];
		        ProcessValue[0][i]=fw_his[k][3*i];
			}
		}
		if(10==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][0]=cont_ao_ks[0];
			ProcessValue[1][1]=cont_ao_ks[1];
			ProcessValue[1][2]=cont_ao_ks[2];
			ProcessValue[1][3]=cont_ao_ks[3];

			ProcessValue[0][0]=ao_top[0];
			ProcessValue[0][1]=ao_top[1];
			ProcessValue[0][2]=ao_top[2];
			ProcessValue[0][3]=ao_top[3];
		}
		if(11==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){for(j=0;j<10;j++)ProcessValue[i][j]=0.0;}
			for(j=0;j<4;j++){
				ProcessValue[1][j]=cont_ao_top[j];
				ProcessValue[0][j]=ao_top[j];
			}
		    ProcessValue[1][6]=cont1[0];
		    ProcessValue[1][7]=cont1[1];
		    ProcessValue[1][8]=fb1[0];
		    ProcessValue[1][9]=fb1[1];
		    ProcessValue[0][6]=cont0[0];
		    ProcessValue[0][7]=cont0[1];
		    ProcessValue[0][8]=fb0[0];
		    ProcessValue[0][9]=fb0[1];
		}
		if(12==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
		        ProcessValue[1][i]=sw_his[30+3*i];
		        ProcessValue[0][i]=sw_his[3*i];
			}
		}

	}
	
	//存储历史数据
	for(i=0;i<3;i++){
		for(j=fw_his_time-1;j>0;j--){
			fw_his[i][j]=fw_his[i][j-1];
			ao_his[i][j]=ao_his[i][j-1];
	        fw_aver_his[i][j]=fw_aver_his[i][j-1];
		}
	}

	for(j=fw_his_time-1;j>0;j--)sw_his[j]=sw_his[j-1];
	sw_his[0]=aipoint[ny1[0]].av;
	cont_sw_zt_1=cont_sw_zt;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}

