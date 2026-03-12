/**************************** con_ecfm.c *********************************************/
/*
   本程序完成煤粉炉各角二次风门开度（4～24个）的自动控制。各角总二次风门4个，共用一个ma序号。
   基本原理：该回路为单环系统，调节二次风门开度，控制二次总风压，二次风压给定值来自con_sf.c。
   (1)自动联锁：    送风、引风门手动 → 该回路手动。
   (2)引机出力限制：引风门开度到上限 → 二次风门不开。
   (3)送风门控制热风压力(sf_p1_flag≠0) → 二次风门停止调节。
   (4)若所有二次风门开度到限，调节总二次风门；若NOX没有调节余量，关总二次风门。
   (5)前馈：内环补偿[0/1]—燃尽风门开度;
		    外环补偿[0]——#1排粉机入口压力;[1]——#2排粉机入口压力;
   (6)风门运行限：操作员站设定各风门的运行下限，根据各风门的运行区间计算其调节过程时的增量分配系数alfa；
   (7)风门开度AO初始化：回路初次投自动、二次风门上限、下限改变，30秒钟计算一次。
   (8)磨断煤时磨送风暂态过程，二次风停止调节mo_dm_sfzt1
*/
#include "proj.h"
void con_ecfm(const short iloop,const short nao_num)
{
	static float fb0_1[2],fb1_1[2],y_his[10],ao_1[30],z_ao_1[4];
	static float z_fw_h_1[4],z_fw_l_1[4],fw_h_1[30],fw_l_1[30];
	static short cont=0,cont_fm=0,z_sd_1,f_sd_1,zd_num_1,zhifxt_run_num_1,cont_xs2=0,y0_erro_cont,cont_ecfs[10];
	static short ifb0_1[2],ifb1_1[2],ifb0_ret_1[2],ifb1_ret_1[2],cont_fb0_delay[2],cont_fb1_delay[2];
	static short cont_fmks[30],cont_fw_erro[30],cont_zfmks[4],cont_zfw_erro[4],cont_top[30],cont_ztop[4];
	float  e[2],de[2],fb[2],du,du_f,du_z,alfa[30],alfa_fq[30],alfa_z[4],aa,bb,cc,dd,ao_aver;
	float  modify_fw_hl[30],limit_run_hl[30],limit_one_run[10],det_ecfs[10];
	short  i,j,k,l,m,zd_num,zd_num_min,fz_loop,xz_xh,ids_xh,fz_time;
	short  f_sd,sd[30],ao_top[30],fecfm_top,layer_num,per_layer_num,iecfs_max[10],iecfs_min[10];
	short  nao[30],nfw[30],nma[30],nai_ecfs[30],nma_all_ao,ny[2],nsp[2];
	short  z_nao[4],z_nfw[4],zao_top[4],z_nma,z_sd,zecfm_top;
	
	aipoint[ai_num-1].av=100.0*iloop;
	loop_call[iloop]=1;

	//数组初始化
	for(i=0;i<30;i++){alfa[i]=1.0;sd[i]=0;nao[i]=-1;nfw[i]=-1;nma[i]=-1;alfa_fq[i]=1.0;modify_fw_hl[i]=0.0;limit_run_hl[i]=0;}
	for(i=0;i<4;i++){alfa_z[i]=0.0;z_nao[i]=-1;z_nfw[i]=-1;}
	for(i=0;i<10;i++){det_ecfs[i]=0.0;iecfs_max[i]=-1;iecfs_min[i]=-1;limit_one_run[i]=0.0;}
	z_nma=-1;z_sd=-1;zecfm_top=0;

	//计算内、外环控制器、被控量AI点及其设定值等序号
	fz_loop=loop[iloop].nfzloop[0];                      if(fz_loop < 0){loop[iloop].wCutWarn=1;loop_call[iloop]=0;return;}//内环无控制器
	if(nao_num>24 || nao_num<1)                                         {loop[iloop].wCutWarn=3;loop_call[iloop]=0;return;}//AO个数>20或为零（防止内存溢出）
	zd_num_min=(short)max(1,0.5*nao_num);
	nao[0]=loop[iloop].nao;               if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=4;loop_call[iloop]=0;return;}//内环AO点序号
	ny[0]=loop[iloop].ny0;                  if(ny[0]<0 || ny[0]>=ai_num){loop[iloop].wCutWarn=5;loop_call[iloop]=0;return;}//内环被控量AI点序号
	nsp[0]=aipoint[ny[0]].nSPPacketOffset;if(nsp[0]<0 || nsp[0]>=sp_num){loop[iloop].wCutWarn=7;loop_call[iloop]=0;return;}//内环设定值数组序号
	xz_xh=loop[iloop].nxz;                if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;loop_call[iloop]=0;return;}//xz参数数组序号
	ids_xh=loop[iloop].nids;           if(ids_xh<0  ||  ids_xh>=ids_num){loop[iloop].wCutWarn=11;loop_call[iloop]=0;return;}//ids参数数组序号

	per_layer_num=(short)max(1.0,xz[xz_xh].xz[1]);
    layer_num=nao_num/per_layer_num;

	fz_time=(short)max(1,fzloop[fz_loop].fzst[8]);	

	//磨断煤时磨送风暂态标志
	mo_dm_sfzt1=0;
	for(i=0;i<zhifxt_num;i++){
		j=ids[ids_xh].PointID[18]+i;
	    if(type_ai == ids[ids_xh].PointType[18] && j>=0 && j<ai_num) mo_dm_sfzt1=mo_dm_sfzt1+(short)fabs(aipoint[j].av);
	}

	//总二次风门参与自动判断
	i=ids[ids_xh].PointID[6]; //#1角二次总风门AO
	if(type_ao==ids[ids_xh].PointType[6] && i>=0 && (i+4)<ao_num){
		z_nao[0]=i;
		z_nma=aopoint[z_nao[0]].nMAPacketOffset;if(z_nma<0 || z_nma>=ma_num){loop[iloop].wCutWarn=14;loop_call[iloop]=0;return;}//总二次风门nMA错 
		if(0==loop_call_1[iloop])MA[z_nma]=manu_flag;//本控制回路初次调用，切手动并初始化
		z_sd=MA[z_nma];
	}
	 
    //总二次风门AO点
	 if(z_sd>=0){
		for(i=0;i<4;i++){
			z_nao[i]=z_nao[0]+i;
		    z_nfw[i]=aopoint[z_nao[i]].nAIID;   if(z_nfw[i]<0 || z_nfw[i]>=ai_num){loop[iloop].wCutWarn=15;loop_call[iloop]=0;return;}//总二次风门FW错
		    if(aipoint[z_nfw[i]].nRet!=0)cont_zfw_erro[i]++;
	        else                         cont_zfw_erro[i]=0;
	        if(cont_zfw_erro[i]>100)     cont_zfw_erro[i]=100;
		}
	}
	
	if(0==con_sf_call){loop[iloop].wCutWarn=50;loop_call[iloop]=0;return;}//送风回路不调用，退出。
	
	//各分二次风门AO点
	for(i=0;i<layer_num;i++){
		aa=0.0;
		for(j=0;j<per_layer_num;j++){
			k=j+per_layer_num*i;
			nao[k]=ids[ids_xh].PointID[i]+j;if(type_ao != ids[ids_xh].PointType[i] || nao[k]<0 || nao[k]>(ao_num-2)){loop[iloop].wCutWarn=100+i;loop_call[iloop]=0;return;}//内环AO点序号
			aa=aa+aopoint[nao[k]].av;
		}
		
		//利用各层风门开度控制AO均值的AI点的SP，引入控制参数：乏气送风的制粉系统du增量系数或热风送风的制粉系统启停时风门运行上下限的修正量
	    j=ids[ids_xh].PointID[8]+i;
		if(type_ai==ids[ids_xh].PointType[8] && j>=0 && j<(ai_num-3)){
			aipoint[j].av=aa/4.0;	
		    aipoint[j].nRet=0;
		    k=aipoint[j].nSPPacketOffset;
		    if(k>=0 && k<sp_num){
				if(0==zhifxt_type){//乏气送粉：du增量系数
					for(j=0;j<per_layer_num;j++)alfa_fq[j+per_layer_num*i]=SP[k];
				}
				else{              //热风送风：启停磨时风门运行上下限的修正量
					for(j=0;j<per_layer_num;j++)modify_fw_hl[j+per_layer_num*i]=SP[k];
				}
			}
		}
	    
		//热风送粉，单磨运行，修正对角二次风
	    j=ids[ids_xh].PointID[9]+i;
		if(type_ai==ids[ids_xh].PointType[9] && j>=0 && j<(ai_num-3)){
			k=aipoint[j].nSPPacketOffset;
			if(k>=0 && k<sp_num)limit_one_run[i]=SP[k];
		}

		//二次风门运行上下限距离限制
		for(j=0;j<per_layer_num;j++){
			limit_run_hl[j+per_layer_num*i]=xz[xz_xh].xz[15+i];
			if(limit_run_hl[j+per_layer_num*i]<0.50){loop[iloop].wCutWarn=150+i;loop_call[iloop]=0;return;}
		}
	}
	
	//二次风门全部MA设置AO点
	j=ids[ids_xh].PointID[19];            if(type_ao != ids[ids_xh].PointType[19] || j<0 || j>=ao_num){loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}//全部操作器MA设置AO点
	nma_all_ao=aopoint[j].nMAPacketOffset;if(nma_all_ao<0 || nma_all_ao>=ma_num)                      {loop[iloop].wCutWarn=119;loop_call[iloop]=0;return;}//所有AO点MA控制
	if(0==loop_call_1[iloop])MA[nma_all_ao]=manu_flag;
    f_sd=MA[nma_all_ao];

    zd_num=0;
	for(i=0;i<nao_num;i++){
		nfw[i]=aopoint[nao[i]].nAIID;           if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;loop_call[iloop]=0;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset; if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;loop_call[iloop]=0;return;}//AO对应MA数组序号
		if(0==loop_call_1[iloop])MA[nma[i]]=manu_flag;//本控制回路初次调用，切手动并初始化

		sd[i]=MA[nma[i]];
		if(auto_flag==sd[i])zd_num++;

		if(aipoint[nfw[i]].nRet!=0)cont_fw_erro[i]++;
		else                       cont_fw_erro[i]=0;
		if(cont_fw_erro[i]>100)    cont_fw_erro[i]=100;

		//二次风速
		j=ids[ids_xh].PointID[7]+i;
		if(type_ai==ids[ids_xh].PointType[7] && ids[ids_xh].PointID[7]>=0 && j<(ai_num-3))nai_ecfs[i]=j;
		else                                                                             {nai_ecfs[i]=-1;nai_ecfs[0]=-1;}
	}
	
	if(aipoint[ny[0]].nRet!=0)y0_erro_cont++;
	else                      y0_erro_cont=0;
	if(y0_erro_cont>100)      y0_erro_cont=100;

	if(cont>0)   cont--;
	if(cont_fm>0)cont_fm--;
	for(i=0;i<2;i++){
		if(cont_fb0_delay[i]>0)cont_fb0_delay[i]--;
		if(cont_fb0_delay[i]<0)cont_fb0_delay[i]++;
		if(cont_fb1_delay[i]>0)cont_fb1_delay[i]--;
		if(cont_fb1_delay[i]<0)cont_fb1_delay[i]++;
	}
	for(i=0;i<10;i++) if(cont_ecfs[i]>0)cont_ecfs[i]--;
	
	//计算内环输出补偿:loop[iloop].nb0[0]燃尽风门开度ao前馈补偿
	fb[0]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb0[i];
		if(j>=0 && j<ai_num){
			if(ifb0_1[i]!=j || ifb0_ret_1[i]!=aipoint[j].nRet)cont_fb0_delay[i]=5;
			aa=aipoint[j].av-fb0_1[i];
			if(fabs(aa)<20.0 && 0==cont_fb0_delay[i] && 0==aipoint[j].nRet)fb[0]=fb[0]+aa*looppara[iloop].fb0[i];
			fb0_1[i]=aipoint[j].av;
			ifb0_ret_1[i]=aipoint[j].nRet;
		}
		else{
			fb0_1[i]=0.0;
			ifb0_ret_1[i]=0;
		}
		ifb0_1[i]=j;
	}

	//计算外环输出补偿：nb1[0-1]：#1、#2排入口门开度AO；
    fb[1]=0.0;
	for(i=0;i<2;i++){
		j=loop[iloop].nb1[i];
	    if(j>=0 && j<ai_num){
			if(ifb1_1[i]!=j || ifb1_ret_1[i]!=aipoint[j].nRet)cont_fb1_delay[i]=5;
			aa=0.0;
			cc=aipoint[j].av;
			dd=0.2;
			if(zhifxt_num>0){
				if(zhifxt_type>0){//钢球磨煤粉炉，热风送粉，启(停)磨时前馈补偿修正
					if(     aipoint[j].av>90.0)cc=72; 
				    else if(aipoint[j].av>80.0)cc=68+0.4*(aipoint[j].av-80); 
				    else if(aipoint[j].av>70.0)cc=63+0.5*(aipoint[j].av-70); 
				    else if(aipoint[j].av>60.0)cc=57+0.6*(aipoint[j].av-60); 
				    else if(aipoint[j].av>50.0)cc=50+0.7*(aipoint[j].av-50); 
				    else                       cc=aipoint[j].av;
					bb=looppara[iloop].fb1[i];
				
					//排入口门初始开度死区内，取消前馈
					cc=max(cc,aipoint[j].fCutLow);
                    fb1_1[i]=max(fb1_1[i],aipoint[j].fCutLow);

					if(pfjdl_his[i][0]>5.0)aa=cc-fb1_1[i];//排粉机运行，前馈补偿有效
			        else                   aa=0.0;        //排粉机停止，取消前馈补偿
			        if(0==zhifxt_qti[i] || zhifxt_qti[i]<-zhfxt_stop_time)aa=0.0; //非启（停）磨倒风期间，前馈补偿取消，2019-3-29，安庆
					if(pfjdl_his[i][1]>5.0 && pfjdl_his[i][0]<5.0){aa=cc;dd=1.0;} //排粉机跳闸，全补偿，2019-04-09，公司
				}
			}
			else{
			    aa=cc-fb1_1[i];
				bb=looppara[iloop].fb1[i];
			}
		    if(fabs(aa)<fabs(aipoint[j].fLimitHigh-aipoint[j].fLimitLow)*dd && 0==cont_fb1_delay[i] && 0==aipoint[j].nRet)fb[1]=fb[1]+aa*bb;
		    fb1_1[i]=cc;
			ifb1_ret_1[i]=aipoint[j].nRet;
		}
		else{
			fb1_1[i]=0.0;
			ifb1_ret_1[i]=0;
		}
		ifb1_1[i]=j;
	}

	e[0]=SP[nsp[0]]-aipoint[ny[0]].av;
	if(0==zhifxt_type)e[0]=0.0;//乏气送粉的二次风门不控制风压

	if(getfirstcall_con() || 0==loop_call_1[iloop]){//启动程序、或初次调用回路，数据初始化
		for(i=0;i<10;i++)y_his[i]=aipoint[ny[0]].av;
		
		//建立总二次风门初始数据
		for(i=0;i<4;i++){
			if(z_nao[i]>=0){
				if(AOTYPE_PULSE==aopoint[z_nao[i]].wType)aopoint[z_nao[i]].av=aipoint[z_nfw[i]].av;//执行器点动，AO跟踪阀位
		        zxq->fdao[z_nao[i]]=0.0;
		        z_fw_h_1[i]=ai_run_h[z_nfw[i]];
		        z_fw_l_1[i]=ai_run_l[z_nfw[i]];
		        z_ao_1[i]=aopoint[z_nao[i]].av;
		    }
		    cont_zfmks[i]=0;
		    cont_zfw_erro[i]=0;
	    }
	    z_sd_1=z_sd;

		//建立分二次风门初始化数据
		for(i=0;i<nao_num;i++){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)aopoint[nao[i]].av=aipoint[nfw[i]].av;//执行器点动，AO跟踪阀位
			zxq->fdao[nao[i]]=0.0;
			cont_fmks[i]=0;
			cont_fw_erro[i]=0;
	    	ao_1[i]=aopoint[nao[i]].av;
            fw_l_1[i]=ai_run_l[nfw[i]];
            fw_h_1[i]=ai_run_h[nfw[i]];
		}
		for(i=0;i<24;i++)cont_top[i]=0;
		for(i=0;i<4;i++) cont_ztop[i]=0;

		//存储分风门全部投自动的MA
		f_sd_1=f_sd;
		zd_num_1=zd_num;
		
        y0_erro_cont=0;
		cont=2;
		cont_xs2=0;
		cont_fm=(short)max(xz[xz_xh].xz[4],5);
		for(i=0;i<10;i++)cont_ecfs[i]=10;
		sf2_top_flag=0;
        con_sf2_call=2;
		zhifxt_run_num_1=zhifxt_run_num;
		return;
	}
	
	for(i=9;i>0;i--)y_his[i]=y_his[i-1];
	y_his[0]=aipoint[ny[0]].av;
	de[0]=-(y_his[0]-y_his[5]);
	
	//计算总二次风门手自动
	if(auto_flag==z_sd){
		for(i=0;i<4;i++){
			if(AOTYPE_PULSE==aopoint[z_nao[i]].wType)zxq->zxqdd[z_nao[i]]=1;
			if(cont_zfw_erro[i]>10){//阀位故障：阀位信号通信返回值连续10次≠0
				z_sd=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(cont_zfmks[i]>=(short)xz[xz_xh].xz[13]){  //阀门卡塞
				z_sd=manu_flag;
			    loop[iloop].wCutWarn=25;
			}
		}
		if(y0_erro_cont>10){//内环信号y0故障
			z_sd=0;
			loop[iloop].wCutWarn=30;
		}
		else if(fabs(e[0])>looppara[iloop].fDifferInner){//内环e0越限
			z_sd=0; 
		    loop[iloop].wCutWarn=31;
		}
		if(manu_flag==yf_loop_auto && first_call_con_1<2 && (short)xz[xz_xh].xz[28]==1){//引风切手动
			z_sd=0; 
		    loop[iloop].wCutWarn=61;
		}
		if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
			z_sd=0; 
			loop[iloop].wCutWarn=200;
		}
	}
	

	//计算分风门手自动:操作分二次风门总MA，所有分风门投（切）自动
	if(manu_flag==f_sd_1 && auto_flag==f_sd && zd_num<zd_num_min) for(i=0;i<nao_num;i++)sd[i]=auto_flag;//分二次风门全投自动
	if(auto_flag==f_sd_1 && manu_flag==f_sd)                      for(i=0;i<nao_num;i++)sd[i]=manu_flag;//分二次风门全切手动
	zd_num=0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i]){
			if(AOTYPE_PULSE==aopoint[nao[i]].wType)zxq->zxqdd[nao[i]]=1;
			if(cont_fw_erro[i]>10){//阀位故障：阀位信号通信返回值连续10次≠0
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=20;
			}
			else if(cont_fmks[i]>=(short)xz[xz_xh].xz[13]){//阀门卡塞
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=25;
			}
			if(y0_erro_cont>10 || -56==aipoint[ny[0]].nRet){//内环信号y0故障
				sd[i]=manu_flag;
			    loop[iloop].wCutWarn=30;
		    }
		    else if(fabs(e[0])>looppara[iloop].fDifferInner){//内环e0越限
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=31;
		    }
		    if(manu_flag==yf_loop_auto && first_call_con_1<2 && (short)xz[xz_xh].xz[28]==1){//引风切手动
				sd[i]=manu_flag;
		        loop[iloop].wCutWarn=61;
		    }
			if(0==fsss_1 && 1==fsss){//灭火保护动作，切手动
				sd[i]=manu_flag;
				loop[iloop].wCutWarn=200;
			}
		}
		if(auto_flag==sd[i])zd_num++;
	}
	if(zd_num>=zd_num_min)f_sd=1;
	else                  f_sd=0; 
	
	if(1==f_sd_1 && 0==f_sd && zd_num>0 && 0==loop[iloop].wCutWarn){//二次风门自动个数少，全部切手动
		for(i=0;i<nao_num;i++)sd[i]=manu_flag;
		zd_num=0;
        loop[iloop].wCutWarn=28;
	}

	//计算回路手自动
	if(f_sd>0 || z_sd>0)sf2_loop_auto=1;
	else                sf2_loop_auto=0;

	//计算总风门的运行上、下限
	aa=max(10.0,xz[xz_xh].xz[6]);//风门上下限最小距离
	if(z_sd>=0){
		for(i=0;i<4;i++){
			if(fabs(ai_run_l[z_nfw[i]]-z_fw_l_1[i])>0.01)ai_run_h[z_nfw[i]]=max(ai_run_h[z_nfw[i]],(ai_run_l[z_nfw[i]]+aa));
		    if(fabs(ai_run_h[z_nfw[i]]-z_fw_h_1[i])>0.01)ai_run_l[z_nfw[i]]=min(ai_run_l[z_nfw[i]],(ai_run_h[z_nfw[i]]-aa));
			if(ai_run_h[z_nfw[i]]>aipoint[z_nfw[i]].fLimitHigh){
				ai_run_h[z_nfw[i]]=aipoint[z_nfw[i]].fLimitHigh;
			    ai_run_l[z_nfw[i]]=min(ai_run_l[z_nfw[i]],(ai_run_h[z_nfw[i]]-aa));
		    }
		    if(ai_run_l[z_nfw[i]]<aipoint[z_nfw[i]].fLimitLow){
			    ai_run_l[z_nfw[i]]=aipoint[z_nfw[i]].fLimitLow;
			    ai_run_h[z_nfw[i]]=max(ai_run_h[z_nfw[i]],(ai_run_l[z_nfw[i]]+aa));
		    }
            ai_run_h[z_nfw[i]]=min(98.0,ai_run_h[z_nfw[i]]);
            ai_run_l[z_nfw[i]]=max(2.00,ai_run_l[z_nfw[i]]);
		}
	}
	
	//计算分风门的运行上、下限
    //启（停）制粉系统，调整二次风门运行上下限
	if(zhifxt_run_num!=zhifxt_run_num_1){
		if(zhifxt_run_num>zhifxt_run_num_1)bb= 1.0; //启制粉
		else                               bb=-1.0; //停制粉
		for(i=0;i<nao_num;i++){
			ai_run_h[nfw[i]]=ai_run_h[nfw[i]]+bb*modify_fw_hl[i];
			ai_run_l[nfw[i]]=ai_run_l[nfw[i]]+bb*modify_fw_hl[i];
		}
	}
    //改变运行上下限时的限制计算
	for(i=0;i<nao_num;i++){
	    aa=limit_run_hl[i];
		if(fabs(ai_run_l[nfw[i]]-fw_l_1[i])>0.01)ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+aa));
	    if(fabs(ai_run_h[nfw[i]]-fw_h_1[i])>0.01)ai_run_l[nfw[i]]=min(ai_run_l[nfw[i]],(ai_run_h[nfw[i]]-aa));
		if(ai_run_h[nfw[i]]>(aipoint[nfw[i]].fLimitHigh)){
			ai_run_h[nfw[i]]=aipoint[nfw[i]].fLimitHigh;
			ai_run_l[nfw[i]]=min(ai_run_l[nfw[i]],(ai_run_h[nfw[i]]-aa));
		}
		if(ai_run_l[nfw[i]]<(aipoint[nfw[i]].fLimitLow)){
			ai_run_l[nfw[i]]=aipoint[nfw[i]].fLimitLow;
			ai_run_h[nfw[i]]=max(ai_run_h[nfw[i]],(ai_run_l[nfw[i]]+aa));
		}
        ai_run_h[nfw[i]]=min(98.0,ai_run_h[nfw[i]]);
        ai_run_l[nfw[i]]=max(2.00,ai_run_l[nfw[i]]);
	}


	//计算总二次风门到限情况
	k=0;j=0;zecfm_top=0;
	if(auto_flag==z_sd){
		for(i=0;i<4;i++){
			zao_top[i]=0;
			if(     aopoint[z_nao[i]].av>(ai_run_h[z_nfw[i]]-0.1)){k++;zao_top[i]= 1;}
			else if(aopoint[z_nao[i]].av<(ai_run_l[z_nfw[i]]+0.1)){j--;zao_top[i]=-1;}
	    }
		if(k == 4)zecfm_top= 1;//到上限
	    if(j ==-4)zecfm_top=-1;//到下限
	}

	//计算分二次风门到限情况
	k=0;j=0;fecfm_top=0;
	for(i=0;i<nao_num;i++){
        ao_top[i]=0;
		if(auto_flag==sd[i]){
			if(     aopoint[nao[i]].av>(ai_run_h[nfw[i]]-0.1)){k++;ao_top[i]= 1;}
			else if(aopoint[nao[i]].av<(ai_run_l[nfw[i]]+0.1)){j--;ao_top[i]=-1;}
		}
	}
	if(k == zd_num)fecfm_top= 1;
    if(j ==-zd_num)fecfm_top=-1;
	if(0==f_sd)    fecfm_top=0;

	//二次风速平衡计算
	if(nai_ecfs[0]>=0){
		//补偿制粉三次风的层数l
		l=0;
		if(1==zhifxt_run_num){
			for(i=0;i<layer_num;i++) if(limit_one_run[i]>0.01)l++;
		}
		
		//调节同层风速平衡
		for(i=l;i<layer_num;i++){
			aa=-10000.0;bb=10000.0;cc=0.0;m=0;
			for(j=0;j<per_layer_num;j++){
				k=per_layer_num*i+j;
			    if(0==aipoint[nai_ecfs[k]].nRet && auto_flag==sd[k]){
					if(aa<aipoint[nai_ecfs[k]].av){aa=aipoint[nai_ecfs[k]].av;iecfs_max[i]=k;}
					if(bb>aipoint[nai_ecfs[k]].av){bb=aipoint[nai_ecfs[k]].av;iecfs_min[i]=k;}
				    cc=cc+aipoint[nai_ecfs[k]].av;
			    	m++;
				}
			}
			if(m>0)cc=cc/(float)m;
			det_ecfs[i]=aa-bb;
			if(iecfs_max[i]>=0 && iecfs_min[i]>=0 && det_ecfs[i]>xz[xz_xh].xz[2] && cc>0.001 && 0==cont_ecfs[i]){
				if(ao_top[iecfs_max[i]]>-1 && ao_top[iecfs_min[i]]<1){
					aopoint[nao[iecfs_max[i]]].av=aopoint[nao[iecfs_max[i]]].av-1.0;
				    aopoint[nao[iecfs_min[i]]].av=aopoint[nao[iecfs_min[i]]].av+1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
				}
			}
		}
		
		//补偿制粉三次风
		for(i=0;i<l;i++){
			if(pfjdl_his[0][0]>10.0){j=per_layer_num*i;   k=j+1;} //甲制粉运行,补偿二次风门1、3角
			else                    {j=per_layer_num*i+1; k=j-1;} //乙制粉运行,补偿二次风门2、4角
			det_ecfs[i]=0.5*(aipoint[nai_ecfs[j]].av+aipoint[nai_ecfs[j+2]].av-aipoint[nai_ecfs[k]].av-aipoint[nai_ecfs[k+2]].av);
			if(0==cont_ecfs[i] && limit_one_run[i]>0.01){
			    m=sd[j]+sd[j+2]+sd[k]+sd[k+2];
			    //调整13、24角的风速
			    if(det_ecfs[i]<limit_one_run[i] && (ao_top[j]+ao_top[j+2])<2 && (ao_top[k]+ao_top[k+2])>-2 && 4==m){
					aopoint[nao[j]].av=aopoint[nao[j]].av+1.0; aopoint[nao[j+2]].av=aopoint[nao[j+2]].av+1.0;
				    aopoint[nao[k]].av=aopoint[nao[k]].av-1.0; aopoint[nao[k+2]].av=aopoint[nao[k+2]].av-1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
			    }
			    if(det_ecfs[i]>(limit_one_run[i]+2*xz[xz_xh].xz[2]) && (ao_top[j]+ao_top[j+2])>-2 && (ao_top[k]+ao_top[k+2])<2 && 4==m){
					aopoint[nao[j]].av=aopoint[nao[j]].av-1.0; aopoint[nao[j+2]].av=aopoint[nao[j+2]].av-1.0;
				    aopoint[nao[k]].av=aopoint[nao[k]].av+1.0; aopoint[nao[k+2]].av=aopoint[nao[k+2]].av+1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
			    }
		    
				//调整1、3角的风速
                m=sd[j]+sd[j+2];
			    if((aipoint[nai_ecfs[j]].av-aipoint[nai_ecfs[j+2]].av)>xz[xz_xh].xz[2] && ao_top[j]>-1 && ao_top[j+2]<1 && 2==m){
					aopoint[nao[j]].av  =aopoint[nao[j]].av  -1.0;
				    aopoint[nao[j+2]].av=aopoint[nao[j+2]].av+1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
				}
			    if((aipoint[nai_ecfs[j]].av-aipoint[nai_ecfs[j+2]].av)<-xz[xz_xh].xz[2] && ao_top[j]<1 && ao_top[j+2]>-1 && 2==m){
				    aopoint[nao[j]].av  =aopoint[nao[j]].av  +1.0;
				    aopoint[nao[j+2]].av=aopoint[nao[j+2]].av-1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
			    }
				    
				//调整2、2角的风速
                m=sd[k]+sd[k+2];
			    if((aipoint[nai_ecfs[k]].av-aipoint[nai_ecfs[k+2]].av)>xz[xz_xh].xz[2] && ao_top[k]>-1 && ao_top[k+2]<1 && 2==m){
				    aopoint[nao[k]].av  =aopoint[nao[k]].av  -1.0;
				    aopoint[nao[k+2]].av=aopoint[nao[k+2]].av+1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
			    }
			    if((aipoint[nai_ecfs[k]].av-aipoint[nai_ecfs[k+2]].av)<-xz[xz_xh].xz[2] && ao_top[k]<1 && ao_top[k+2]>-1 && 2==m){
				    aopoint[nao[k]].av  =aopoint[nao[k]].av  +1.0;
				    aopoint[nao[k+2]].av=aopoint[nao[k+2]].av-1.0;
				    cont_ecfs[i]=(short)xz[xz_xh].xz[3];
			    }
			}
		}
	}

	
	//总风门卡塞计时
	if(z_sd>=0){
		for(i=0;i<4;i++){
			if(fabs(aopoint[z_nao[i]].av-aipoint[z_nfw[i]].av)>looppara[iloop].fDifferFw)cont_zfmks[i]++;
   	        else cont_zfmks[i]=0;
            if(aopoint[z_nao[i]].av>95.0 && aipoint[z_nfw[i]].av>95.0)cont_zfmks[i]=0;
	    	if(cont_zfmks[i]>9999)cont_zfmks[i]=9999;
	    }
	}
    //分风门卡塞计时
	for(i=0;i<nao_num;i++){
		if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>looppara[iloop].fDifferFw)cont_fmks[i]++;     
		else cont_fmks[i]=0;
        if(aopoint[nao[i]].av>95.0 && aipoint[nfw[i]].av>95.0)cont_fmks[i]=0;
        if(cont_fmks[i]>9999)cont_fmks[i]=9999;
	}
	
	//计算分风门分配系数：alfa[0-23]
	aa=0.0;bb=0.0;
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i])aa=aa+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
		bb=bb+(ai_run_h[nfw[i]]-ai_run_l[nfw[i]]);
	}
	
	for(i=0;i<nao_num;i++){
		if(bb>0.01)alfa[i]=nao_num*(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/bb;
		if(auto_flag==sf2_loop_auto){
			if(aa>0.01 && auto_flag==sd[i])alfa[i]=zd_num*(ai_run_h[nfw[i]]-ai_run_l[nfw[i]])/aa;
		    else                           alfa[i]=0.0;
		}
	}
	
	//计算总二次风门分配系数：alfa_z[0-3]
    if(z_sd>=0){
		aa=0.0;
	    for(i=0;i<4;i++)aa=aa+(ai_run_h[z_nfw[i]]-ai_run_l[z_nfw[i]]);
	    for(i=0;i<4;i++){
			if(aa>0.01)alfa_z[i]=4.0*(ai_run_h[z_nfw[i]]-ai_run_l[z_nfw[i]])/aa;
	        else       alfa_z[i]=0.0;
		}
	}

	//控制循环体
	du=0.0;du_f=0.0;du_z=0.0;
	if(auto_flag==sf2_loop_auto){//回路为自动状态
		if(0==cont){
			du=fuzzy(fz_loop, e[0], de[0]);
			if(fabs(du)>0.00001)cont=fz_time;
			else                cont=1;
		}
		
        du=du+fb[0]+fb[1]+du_sf2;

		if(mo_dm_sfzt1!=0)du=0.0;//磨断煤时磨送风暂态，二次风停止调节，防止互扰震荡2019-10-17

		if(sf_p1_flag && sf_top_flag<1){//来自con_sf.c，送风门控制热风压力，二次风门停止调节
			cont=2*fz_time;
			du=0.0;
		}
        
		if(0==zhifxt_qt){//制粉系统稳定，送风二次风配合调节
			if((du_sf2<0.0 || O2_state>0) && P2_state>0 && sf_top_flag>-1)du=0.0;//氧量高、风压高、二次风门不调节（关送风）；
            if((du_sf2>0.0 || O2_state<0) && P2_state<0 && sf_top_flag< 1)du=0.0;//氧量低、风压低、二次风门不调节（开送风）；
		}
	   
		//引风自动对二次风门的限制；
		if(du>0.0 && (yf_fh>95.0    || Ps_state>= 3 || P2_state<0))du=0.0;//引风AO到上限、或炉膛压力特高、二次风压低，风门不开
		if(du<0.0 && (yf_top_flag<0 || Ps_state<=-2))              du=0.0;//引风AO到下限、或炉膛压力特低，风门不开
		
		//送风自动对二次风门的限制
		if(sf_top_flag<0 && du>0.0 && O2_state>0)du=0.0;//送风全关、二次风门不开；可以保持高风压，防止氧量进一步升高
//		if(P2_state<0 && sf_top_flag>0 && du>0.0)du=0.0;
		if(aipoint[ny[0]].av<sp_p2_m && sf_top_flag>0 && du>0.0)du=0.0;//风压低、送风全开、二次风门不开;2018-11-04齐鲁

		//二次风关限制；
		
		//二次风门与总二次风门配合:二次风门手动、全开、接近全开且总二次风门自动，只调节二次总风门
		if(1==f_sd){
			if(     du>0.0 && fecfm_top>0)du_z=du;
			else if(du<0.0 && fecfm_top<0)du_z=du;
			else                          du_f=du; 
		}
		else du_z=du;

		if(1==z_sd){
			if(zecfm_top>0)du_z=min(0.0,du_z);
			if(zecfm_top<0)du_z=max(0.0,du_z);
		}
		else               du_z=0.0; 
    }
	else{ //手动控制状态
		du=0.0;
		cont=0;
		sf2_top_flag=0;
	}
    
	du_z=du_z*xz[xz_xh].xz[8];

	//分二次风门AO初始化：
	if(auto_flag==f_sd && 1==(short)xz[xz_xh].xz[26]){
		aa=0.0;bb=0.0;
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				aa=aa+fabs(ai_run_l[nfw[i]]-fw_l_1[i])+fabs(ai_run_h[nfw[i]]-fw_h_1[i]);
			    bb=bb+aopoint[nao[i]].av-ai_run_l[nfw[i]];
			}
		}
//	    if(1==first_call_con_1 || aa>0.01 || zd_num>zd_num_1){
	    if(aa>0.01 || manu_flag==f_sd_1){
			for(i=0;i<nao_num;i++)	if(auto_flag==sd[i])aopoint[nao[i]].av=ai_run_l[nfw[i]]+alfa[i]*bb/zd_num;
		}
	}
	
	//计算分二次风门控制输出
	if(auto_flag==f_sd && 0==first_call_con_1){
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				aopoint[nao[i]].av=aopoint[nao[i]].av+du_f*alfa[i]*alfa_fq[i];
			    aopoint[nao[i]].av=max(aopoint[nao[i]].av,ai_run_l[nfw[i]]);
			    aopoint[nao[i]].av=min(aopoint[nao[i]].av,ai_run_h[nfw[i]]);
		    
			    //脉冲执行器控制输出
				if(1==zxq->zxqdd[nao[i]]){
					bb=aopoint[nao[i]].av-aipoint[nfw[i]].av;
					if(     fabs(bb)>15.0)aa=0.8*bb;
			        else if(fabs(bb)>10.0)aa=0.7*bb;
			        else if(fabs(bb)>5.0 )aa=0.6*bb;
			        else if(fabs(bb)>2.0 )aa=0.5*bb;
			        else if(fabs(bb)>1.5 )aa=0.4*bb;
			        else if(fabs(bb)>1.0 )aa=0.3*bb;
			        else                  aa=0.2*bb;
	     	        aa=max(aa,-10.0);
				    aa=min(aa,10.0);
			        if(fabs(bb)>xz[xz_xh].xz[5] && !cont_fm){
						zxq->fdao[nao[i]]=zxq->fdao[nao[i]]+aa;
	                    if(aipoint[nfw[i]].av<ai_run_l[nfw[i]] && zxq->fdao[nao[i]]<0.0)zxq->fdao[nao[i]]=0.0;
				        if(aipoint[nfw[i]].av>ai_run_h[nfw[i]] && zxq->fdao[nao[i]]>0.0)zxq->fdao[nao[i]]=0.0;
			        }
				
			        //长时间超上限，不发开脉冲；长时间超下限，不发关脉冲；
					k=300;
			        if(     ao_top[i]>0)cont_top[i]++;
			        else if(ao_top[i]<0)cont_top[i]--;
			        else                cont_top[i]=0; 
			        if(cont_top[i]> k){cont_top[i]= k+1; zxq->fdao[nao[i]]=min(0.0,zxq->fdao[nao[i]]);}
			        if(cont_top[i]<-k){cont_top[i]=-k-1; zxq->fdao[nao[i]]=max(0.0,zxq->fdao[nao[i]]);}
				}
				else cont_top[i]=0;			
			}
		}
	}
	else {for(i=0;i<nao_num;i++)cont_top[i]=0;}


	//计算总二次风门控制输出
	if(auto_flag==z_sd && 0==first_call_con_1){
		//各角总二次风门AO值初始化：初次投自动、fortst_call结束、上下限改变
	    aa=0.0;
		for(i=0;i<4;i++)aa=aa+fabs(ai_run_l[z_nfw[i]]-z_fw_l_1[i])+fabs(ai_run_h[z_nfw[i]]-z_fw_h_1[i]);
//		if(1==first_call_con_1 || aa>0.01 || manu_flag==z_sd_1){
		if(aa>0.01 || manu_flag==z_sd_1){
			bb=0.0;
		    for(i=0;i<4;i++)bb=bb+aopoint[z_nao[i]].av-ai_run_l[z_nfw[i]];
            for(i=0;i<4;i++)aopoint[z_nao[i]].av=ai_run_l[z_nfw[i]]+alfa_z[i]*bb/4.0;
		}

		for(i=0;i<4;i++){
			aopoint[z_nao[i]].av=aopoint[z_nao[i]].av+du_z*alfa_z[i];
			aopoint[z_nao[i]].av=min(aopoint[z_nao[i]].av,ai_run_h[z_nfw[i]]);
			aopoint[z_nao[i]].av=max(aopoint[z_nao[i]].av,ai_run_l[z_nfw[i]]);

			//脉冲控制输出
			if(1==zxq->zxqdd[z_nao[i]]){
				bb=aopoint[z_nao[i]].av-aipoint[z_nfw[i]].av;
				if(     fabs(bb)>15.0)aa=0.8*bb;
			    else if(fabs(bb)>10.0)aa=0.7*bb;
			    else if(fabs(bb)>5.0 )aa=0.6*bb;
			    else if(fabs(bb)>2.0 )aa=0.5*bb;
			    else if(fabs(bb)>1.5 )aa=0.4*bb;
			    else if(fabs(bb)>1.0 )aa=0.3*bb;
			    else                  aa=0.2*bb;
	     	    aa=max(aa,-10.0);
			    aa=min(aa,10.0);
     		    if(fabs(bb)>xz[xz_xh].xz[5] && !cont_fm){
	    			zxq->fdao[z_nao[i]]=zxq->fdao[z_nao[i]]+aa;
		    		if(aipoint[z_nfw[i]].av<ai_run_l[z_nfw[i]]  && zxq->fdao[z_nao[i]]<0.0)zxq->fdao[z_nao[i]]=0.0;
			        if(aipoint[z_nfw[i]].av>ai_run_h[z_nfw[i]]  && zxq->fdao[z_nao[i]]>0.0)zxq->fdao[z_nao[i]]=0.0;
				}

				//长时间超上限，不发开脉冲；长时间超下限，不发关脉冲；
				k=300;
	            if(     zao_top[i]>0)cont_ztop[i]++;
	            else if(zao_top[i]<0)cont_ztop[i]--;
	            else                 cont_ztop[i]=0; 
	            if(cont_ztop[i]> k){cont_ztop[i]= k+1; zxq->fdao[z_nao[i]]=min(0.0,zxq->fdao[z_nao[i]]);}
	            if(cont_ztop[i]<-k){cont_ztop[i]=-k-1; zxq->fdao[z_nao[i]]=max(0.0,zxq->fdao[z_nao[i]]);}
			}
		    else cont_ztop[i]=0;
		}
	}
	else {for(i=0;i<4;i++)cont_ztop[i]=0;}
	 
	//AO计算错，|ao-ao_1|过大，切手动
	aa=0.0;
	for(i=0;i<nao_num;i++) if(auto_flag==sd[i])aa=aa+aopoint[nao[i]].av-ao_1[i];
	aa=aa/(float)zd_num;
	if(auto_flag==f_sd){
       	if(fabs(aa)>looppara[iloop].fDifferFw){//AO变化过大
       		loop[iloop].wCutWarn=26;
	       	for(i=0;i<nao_num;i++){
       			aopoint[nao[i]].av=ao_1[i];
	     		zxq->fdao[nao[i]]=0.0;
				sd[i]=manu_flag;
			}
		}
	}

	//总二次风门AO错，切手动
	aa=0.0;
	if(auto_flag==z_sd){
		for(i=0;i<4;i++)aa=aa+aopoint[z_nao[i]].av-z_ao_1[i];
		aa=aa/4.0;
       	if(fabs(aa)>looppara[iloop].fDifferFw){//AO变化过大
       		loop[iloop].wCutWarn=27;
	       	z_sd=manu_flag;
			for(i=0;i<4;i++){
				aopoint[z_nao[i]].av=z_ao_1[i];
	     		zxq->fdao[z_nao[i]]=0.0;
			}
		}
	}
    
	sf2_top_flag=0;
	if(     zecfm_top>0)sf2_top_flag= 1;
	else if(zecfm_top<0)sf2_top_flag=-1;
	else if(fecfm_top>0)sf2_top_flag= 1;
	else if(fecfm_top<0)sf2_top_flag=-1;
	
	//计算二次风门关裕度
	aa=0.0;k=0;
	if(1==f_sd){
		for(i=0;i<nao_num;i++){
			if(auto_flag==sd[i]){
				k++;
				aa=aa+aopoint[nao[i]].av-ai_run_l[nfw[i]];
			}
		}
		if(k>1)ecfm_low_yd=aa/k;
	}
	else ecfm_low_yd=50.0;
	if(auto_flag==z_sd && zecfm_top>-1)ecfm_low_yd=max(50.0,ecfm_low_yd);//总二次风门投自动，修正二次风门的low_yd计算

	//计算二次风负荷率
	ao_aver=0.0;
	for(i=0;i<nao_num;i++)ao_aver=ao_aver+aopoint[nao[i]].av;
	ao_aver=ao_aver/(float)nao_num;
	if(1==f_sd)sf2_fh=xz[xz_xh].xz[7]+(1.0-xz[xz_xh].xz[7])*ao_aver/95.0;
	else       sf2_fh=1.0;
//	if(sf_top_flag>0 && (sf2_top_flag>0 || aipoint[ny[0]].av<P2_l_top))sf2_fh=1.0;
	if(sf_top_flag>0 && (sf2_top_flag>0 || aipoint[ny[0]].av<sp_p2_m))sf2_fh=1.0; //2018-11-04齐鲁
	sf2_fh=max(0.50,sf2_fh);
	sf2_fh=min(1.00,sf2_fh);
	if(auto_flag==z_sd && zecfm_top<1)sf2_fh=min(0.60,sf2_fh);
	

	//二次风门对引风的前馈计算
	j=ids[ids_xh].PointID[17];
	if(type_ai == ids[ids_xh].PointType[17] && j>=0 && j<ai_num){
		bb=max(50.0,xz[xz_xh].xz[12]);bb=min(100.0,bb);
		aa=0.0;
	    for(i=0;i<nao_num;i++){
			if(aopoint[nao[i]].av>bb)aa=aa+bb+(aopoint[nao[i]].av-bb)*bb/aopoint[nao[i]].av;//二次风门饱和非线性
		    else                     aa=aa+aopoint[nao[i]].av;
	    }
		if(z_sd>=0){
			for(i=0;i<4;i++){
				if(aopoint[z_nao[i]].av>bb)aa=aa+layer_num*(bb+(aopoint[z_nao[i]].av-bb)*bb/aopoint[z_nao[i]].av);//二次风门饱和非线性
		        else                       aa=aa+layer_num*aopoint[z_nao[i]].av;
			}
	    }
	    if(z_sd>=0)aa=aa/(2*nao_num);
		else       aa=aa/nao_num;
		aipoint[j].av=aa;
		aipoint[j].nRet=0;
		
		k=loop[iloop].nb0[0];//燃尽风门AO均值
		if(k>=0 && k<ai_num && ifb0_1[0]==k)aipoint[j].av=aipoint[j].av+aipoint[k].av*fabs(looppara[iloop].fb0[0]);
		if(ifb0_1[0]!=k)                    aipoint[j].nRet=-1;//初次加入阻尼，无扰

		if(cont_sfzn!=0)aipoint[j].nRet=-3;//送风振荡，取消二次风对引风前馈
	}

	if(loop[iloop].nCutWarnxh==loop_display){ //显示过程变量
		ProcessValue[1][0]=du_sf2;
		ProcessValue[1][1]=cont_fm;
		ProcessValue[1][2]=du_z;
		ProcessValue[1][3]=cont;
	
		j=0;
		for(i=0;i<nao_num;i++)j=max(j,cont_fmks[i]);
		for(i=0;i<4;i++)      j=max(j,cont_zfmks[i]);
		ProcessValue[1][4]=j; //阀门卡塞计时
		
		ProcessValue[1][5]=zhifxt_run_num;
		ProcessValue[1][6]=zecfm_top;
		ProcessValue[1][7]=sf_p1_flag;
		ProcessValue[1][8]=P2_state;
		ProcessValue[1][9]=sf2_fh;

		ProcessValue[0][0]=e[0];
		ProcessValue[0][1]=de[0];
		ProcessValue[0][2]=du_f;

		ProcessValue[0][3]=zd_num;//f_sd;
		ProcessValue[0][4]=z_sd;
		ProcessValue[0][5]=sf2_top_flag;
		ProcessValue[0][6]=fecfm_top;
		ProcessValue[0][7]=sf2_loop_auto;
		ProcessValue[0][8]=O2_state;
		ProcessValue[0][9]=fb[0]+fb[1];
		
		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=det_ecfs[i];
			    ProcessValue[0][i]=cont_ecfs[i];  
			}
            ProcessValue[0][9]=l;
		}
		if(2==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=aopoint[nao[i]].av;
				ProcessValue[0][i]=aipoint[nfw[i]].av;
			}
		}
		if(3==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				k=i+10;
				ProcessValue[1][i]=aopoint[nao[k]].av;
				ProcessValue[0][i]=aipoint[nfw[k]].av;
			}
		}
		if(nai_ecfs[0]>=0){
			if(4==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
				    ProcessValue[1][i]=aipoint[nai_ecfs[i]].av;
					ProcessValue[0][i]=aopoint[nao[i]].av;
				}
			}
			if(5==(short)xz[xz_xh].xz[29]){
				for(i=0;i<10;i++){
					k=i+10;
				    ProcessValue[1][i]=aipoint[nai_ecfs[k]].av;
					ProcessValue[0][i]=aopoint[nao[k]].av;
				}
			}
		}
	   
		if(9==(short)xz[xz_xh].xz[29]){//显示alfa
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa[10+i];
				ProcessValue[0][i]=alfa[i];  
			}
		}
		if(91==(short)xz[xz_xh].xz[29]){//显示alfa_fq
			for(i=0;i<10;i++){
				ProcessValue[1][i]=alfa_fq[10+i];
				ProcessValue[0][i]=alfa_fq[i];  
			}
		}
		if(92==(short)xz[xz_xh].xz[29]){//显示alfa_fq
			for(i=0;i<10;i++){
				ProcessValue[1][i]=modify_fw_hl[i];
				ProcessValue[0][i]=limit_run_hl[i];
			}
		}
		if(93==(short)xz[xz_xh].xz[29]){//显示alfa_fq
			for(i=0;i<10;i++){
				ProcessValue[1][i]=modify_fw_hl[10+i];
				ProcessValue[0][i]=limit_run_hl[10+i];
			}
		}
		if(94==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=modify_fw_hl[20+i];
				ProcessValue[0][i]=limit_run_hl[20+i];
			}
		}
		if(95==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=det_ecfs[i];
				ProcessValue[0][i]=limit_one_run[i];  
			}
		}
		if(13==(short)xz[xz_xh].xz[29]){
			ProcessValue[0][2]=mo_dm_sfzt1;
			ProcessValue[0][3]=sf_top_flag;
			ProcessValue[0][4]=sf2_top_flag;
			ProcessValue[0][5]=O2_state;
			ProcessValue[0][6]=P2_state;
		}
		if(15==(short)xz[xz_xh].xz[29]){
			ProcessValue[1][8]=zhifxt_qti[0];
			ProcessValue[1][9]=zhifxt_qti[1];
		}
		if(16==(short)xz[xz_xh].xz[29] && z_sd>=0){
			for(i=0;i<4;i++){
				ProcessValue[1][i]=z_nao[i];ProcessValue[1][5+i]=z_nfw[i];
				ProcessValue[0][i]=z_nma;
			}
			ProcessValue[0][5]=du_z;
			ProcessValue[0][6]=zecfm_top;
			ProcessValue[0][7]=z_sd;
		}
		if(21==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=cont_fmks[10+i];
				ProcessValue[0][i]=cont_fmks[i];
			}
		}
		if(22==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=cont_fw_erro[10+i];
				ProcessValue[0][i]=cont_fw_erro[i];
			}
		}
		if(23==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[1][i]=cont_zfmks[i];
			    ProcessValue[0][i]=cont_zfw_erro[i];
			}
		}
		if(24==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[1][i]=ai_run_h[z_nfw[i]];
			    ProcessValue[0][i]=ai_run_l[z_nfw[i]];
			}
			for(i=6;i<10;i++)ProcessValue[0][i]=alfa_z[i-6];
		}
		if(25==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ai_run_h[nfw[i]];
			    ProcessValue[0][i]=ai_run_l[nfw[i]];
			}
		}
		if(26==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ai_run_h[nfw[i+10]];
			    ProcessValue[0][i]=ai_run_l[nfw[i+10]];
			}
		}
		if(27==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=loop_call[i+10];
			    ProcessValue[0][i]=loop_call[i];
			}
		}
		if(28==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=zxq->fdao[nao[i]];
			    ProcessValue[0][i]=cont_top[i];
			}
		}
		if(29==(short)xz[xz_xh].xz[29]){
			k=10;
			for(i=0;i<10;i++){
				ProcessValue[1][i]=zxq->fdao[nao[i+k]];
			    ProcessValue[0][i]=cont_top[i+k];
			}
		}
		if(30==(short)xz[xz_xh].xz[29]){
			k=20;
			for(i=0;i<4;i++){
				ProcessValue[1][i]=zxq->fdao[nao[i+k]];
			    ProcessValue[0][i]=cont_top[i+k];
			}
		}
		if(31==(short)xz[xz_xh].xz[29]){
			for(i=0;i<4;i++){
				ProcessValue[1][i]=zxq->fdao[z_nao[i]];
			    ProcessValue[0][i]=cont_ztop[i];
			}
		}
		if(32==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=iecfs_max[i];
				ProcessValue[0][i]=iecfs_min[i];  
			}
		}
		if(33==(short)xz[xz_xh].xz[29]){
			for(i=0;i<10;i++){
				ProcessValue[1][i]=ao_top[10+i];
				ProcessValue[0][i]=ao_top[i];  
			}
		}
	}
	
	for(i=0;i<nao_num;i++){
		if(0==zxq->zxqdd[nao[i]])zxq->fdao[nao[i]]=0.0;
		else if(manu_flag==sd[i])aopoint[nao[i]].av=aipoint[nfw[i]].av;//脉冲控制，手动，AO跟踪阀位
		MA[nma[i]]=sd[i];
	}
	MA[nma_all_ao]=f_sd;
	f_sd_1=f_sd;

    //分二次风门数据存储
	for(i=0;i<nao_num;i++){
		ao_1[i]=aopoint[nao[i]].av;
        fw_l_1[i]=ai_run_l[nfw[i]];
        fw_h_1[i]=ai_run_h[nfw[i]];
	}

	//总二次风门数据存储
	if(z_sd>=0){
	    MA[z_nma]=z_sd;
		for(i=0;i<4;i++){
		    z_ao_1[i]=aopoint[z_nao[i]].av;
            z_fw_h_1[i]=ai_run_h[z_nfw[i]];
            z_fw_l_1[i]=ai_run_l[z_nfw[i]];
		}
	    z_sd_1=z_sd;
	}
	
	if(!cont_fm)cont_fm=(short)max(xz[xz_xh].xz[4],5);
	zd_num_1=zd_num;
	zhifxt_run_num_1=zhifxt_run_num;

    con_sf2_call=2;

	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
