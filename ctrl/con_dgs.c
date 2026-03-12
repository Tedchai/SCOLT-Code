/******************************** con_dgs.c **********************************/
/*
   MOD：0——停止倒；1——主倒副; 2——副倒主。
   i:0—主给水门，1—副给水门；
   nao[i]——给水门AO；ndo_open[i]——开给水门DO；ndo_close[i]——关给水门DO；ndi_open[i]——电动门开位；ndi_close[i]——电动门关位；
   fm_top:给水调节门位置，0中间位，1全开，-1全关；
   ddm_top：给水电动门位置，0中间位，1全开，-1全关；
*/
#include "proj.h"
void con_dgs(const short iloop,const short nao_num)
{
	static float ao_1[2],mod_1;
	static short cont0,cont_ys;
	float  e[2],du[2],step,du_tmp;
	short  ny[2],nsp[2],nfw[2],nma[2],nao[2],sd[2],ndo_open[2],ndo_close[2],ndi_open[2],ndi_close[2],fm_top[2],ddm_top[2];
	short  zd_num,xz_xh,ids_xh,mod_xh,i,j;
	
	aipoint[ai_num-1].av=100.0*iloop;

	//计算内、外环控制器、被控量AI点及其设定值等序号
	if(nao_num!=2)                                                 {loop[iloop].wCutWarn=2;return;}//AO个数错
	nao[0]=loop[iloop].nao;          if(nao[0]<0 || nao[0]>=ao_num){loop[iloop].wCutWarn=3;return;}//主给水门
	ny[0]=loop[iloop].ny0;                if(ny[0]<0   || ny[0]>=ai_num){loop[iloop].wCutWarn=5;return;}//内环被控量AI点序号
	ny[1]=loop[iloop].ny1;                if(ny[1]<0   || ny[1]>=ai_num){loop[iloop].wCutWarn=6;return;}//外环被控量AI点序号
	nsp[0]=aipoint[ny[0]].nSPPacketOffset;if(nsp[0]<0 || nsp[0]>=sp_num){loop[iloop].wCutWarn=7;return;}//内环设定值数组序号
	nsp[1]=aipoint[ny[1]].nSPPacketOffset;if(nsp[1]<0 || nsp[1]>=sp_num){loop[iloop].wCutWarn=8;return;}//外环设定值数组序号
	mod_xh=loop[iloop].nModxh;      if(mod_xh<0 || mod_xh>=mod_num){loop[iloop].wCutWarn=9;return;}//控制模式数组序号
	xz_xh=loop[iloop].nxz;           if(xz_xh<0  ||  xz_xh>=xz_num){loop[iloop].wCutWarn=10;return;}//校正参数数组序号
	ids_xh=loop[iloop].nids;        if(ids_xh<0 || ids_xh>=ids_num){loop[iloop].wCutWarn=11;return;}//校正参数数组序号
	
	nao[1]=ids[ids_xh].PointID[0];if(type_ao!=ids[ids_xh].PointType[0] || nao[1]<0 || nao[1]>=ao_num){loop[iloop].wCutWarn=4;return;}//副给水门
	for(i=0;i<2;i++){
		j=1+i;
		ndo_open[i]=ids[ids_xh].PointID[j]; if(type_do!=ids[ids_xh].PointType[j] || ndo_open[i]<0  || ndo_open[i]>=do_num ){loop[iloop].wCutWarn=12+i;return;}//do点错
		j=3+i;
		ndo_close[i]=ids[ids_xh].PointID[j];if(type_do!=ids[ids_xh].PointType[j] || ndo_close[i]<0 || ndo_close[i]>=do_num){loop[iloop].wCutWarn=14+i;return;}//do点错
		j=5+i;
		ndi_open[i]=ids[ids_xh].PointID[j]; if(type_di!=ids[ids_xh].PointType[j] || ndi_open[i]<0  || ndi_open[i]>=di_num ){loop[iloop].wCutWarn=16+i;return;}//di点错
		j=7+i;
		ndi_close[i]=ids[ids_xh].PointID[j];if(type_di!=ids[ids_xh].PointType[j] || ndi_close[i]<0 || ndi_close[i]>=di_num){loop[iloop].wCutWarn=18+i;return;}//di点错
	}


	for(i=0;i<nao_num;i++){
		nfw[i]=aopoint[nao[i]].nAIID;          if(nfw[i]<0 || nfw[i]>=ai_num){loop[iloop].wCutWarn=12;return;}//AO对应阀位AI点序号
		nma[i]=aopoint[nao[i]].nMAPacketOffset;if(nma[i]<0 || nma[i]>=ma_num){loop[iloop].wCutWarn=13;return;}//AO对应MA数组序号
		sd[i]=MA[nma[i]];

		//计算电动门到限
		if(      dipoint[ndi_open[i]].dv && !dipoint[ndi_close[i]].dv)ddm_top[i]= 1;//开
		else if(!dipoint[ndi_open[i]].dv &&  dipoint[ndi_close[i]].dv)ddm_top[i]=-1;//关
		else                                                          ddm_top[i]= 0;//中
	}

	if(cont0>0)  cont0--;
	if(cont_ys>0)cont_ys--;
		
	for(i=0;i<2;i++)e[i]=SP[nsp[i]]-aipoint[ny[i]].av;

	if(getfirstcall_con()){//启动程序初始化
		cont0=0;
		cont_ys=0;
		cont_dgs=0;
		MOD[mod_xh]=0;
		mod_1=MOD[mod_xh];
		for(i=0;i<2;i++)ao_1[i]=aopoint[nao[i]].av;
		return;
	}
	
	//根据mod计算手自动
	if(mod_1==0 && MOD[mod_xh]>0 )for(i=0;i<nao_num;i++)sd[i]=auto_flag;//启动倒给水操作，所有门投自动
	if(mod_1>0  && MOD[mod_xh]==0)for(i=0;i<nao_num;i++)sd[i]=manu_flag;//停止倒给水操作，所有门切手动
	
	if(MOD[mod_xh]>0)cont_dgs=5;//倒给水期间，loop2配合。
	
	
	zd_num=0;
	for(i=0;i<nao_num;i++)if(auto_flag==sd[i])zd_num++;
	
	if(zd_num!=2)MOD[mod_xh]=0;

	step=max(0.0,xz[xz_xh].xz[1]);//倒给水门步长
	
	//自动控制循环体
    du_tmp=0.0;for(i=0;i<nao_num;i++)du[i]=0.0;
	if(MOD[mod_xh]>0){
		//倒给水前准备：开电动门
		if(1==MOD[mod_xh]){//主倒副，开副给水电动门
			if(1!=mod_1){SetDO(ndo_open[1],1);SetDO(ndo_close[1],0);}
			if(ddm_top[1]<1)cont_ys=10;
		}
		if(2==MOD[mod_xh]){//副倒主，开主给水电动门
			if(2!=mod_1){SetDO(ndo_open[0],1);SetDO(ndo_close[0],0);}
			if(ddm_top[0]<1)cont_ys=10;
		}

		du_tmp=(aopoint[nao[0]].av+aopoint[nao[1]].av-ao_1[0]-ao_1[1])/2.0;

		if(MOD[mod_xh]>0){
			if(fabs(e[0])>xz[xz_xh].xz[2] || fabs(e[1])>xz[xz_xh].xz[3])                                       cont_ys=(short)max(cont_ys,xz[xz_xh].xz[4]); //水位、流量偏差大，暂停
		    for(i=0;i<nao_num;i++)if(fabs(aopoint[nao[i]].av-aipoint[nfw[i]].av)>0.7*looppara[iloop].fDifferFw)cont_ys=(short)max(cont_ys,5.0);             //阀门动作慢，暂停
		}
			
		if(1==MOD[mod_xh]){          //主倒副：关AO[0]，开AO[1]
			if(!cont_ys){
				if(fabs(du_tmp)>step){
					if(du_tmp>0.0)du[1]=du_tmp;
					else          du[0]=du_tmp;
				}
				else{
					du[1]=step;
					du[0]=du_tmp-step;
				}
			}
			else{                    //水位不稳，停止倒水
				if(aopoint[nao[0]].av>10.0 && aopoint[nao[1]].av>10.0){
					if(du_tmp>0.0)du[1]=du_tmp;
					else          du[0]=du_tmp;
				}
				else{
					if(aopoint[nao[0]].av>aopoint[nao[1]].av)du[0]=du_tmp;
					else                                     du[1]=du_tmp;
				}
			}
		}
		else if(2==MOD[mod_xh]){         //副倒主：关AO[1]，开AO[0]
			if(!cont_ys){    //水位稳定，倒水工作
				if(fabs(du_tmp)>step){
					if(du_tmp>0.0)du[0]=du_tmp;
					else          du[1]=du_tmp;
				}
				else{
					du[0]=step ;
					du[1]=du_tmp-step;
				}
			}
			else{                    //水位不稳，停止倒水
				if(aopoint[nao[0]].av>10.0 && aopoint[nao[1]].av>10.0){
					if(du_tmp>0.0)du[0]=du_tmp;
					else          du[1]=du_tmp;
				}
				else{
					if(aopoint[nao[0]].av>aopoint[nao[1]].av)du[0]=du_tmp;
					else                                     du[1]=du_tmp;
				}
			}
		}
		du[1]=du[1]*max(0.0,xz[xz_xh].xz[5]);//副给水门修正
	}
	else{ //回路为手动控制状态
		cont0=0;
		cont_ys=0;
	}
	
	//计算控制输出增量
	for(i=0;i<nao_num;i++){
		if(auto_flag==sd[i] && 0==first_call_con_1 && MOD[mod_xh]>0){
			if(aopoint[nao[i]].av>(aipoint[nfw[i]].av+0.7*looppara[iloop].fDifferFw) && du[i]>0.0)du[i]=0.0;
			if(aopoint[nao[i]].av<(aipoint[nfw[i]].av-0.7*looppara[iloop].fDifferFw) && du[i]<0.0)du[i]=0.0;
		    aopoint[nao[i]].av=ao_1[i]+du[i];
		    aopoint[nao[i]].av=max(aopoint[nao[i]].av,0.0);
		    aopoint[nao[i]].av=min(aopoint[nao[i]].av,aipoint[nfw[i]].fRunHigh);
		}
	}
	
	//计算阀门到限
	for(i=0;i<nao_num;i++){
		//阀门到限
		if(aopoint[nao[i]].av>(aipoint[nfw[i]].fRunHigh-0.01))fm_top[i]= 1;//上限
		else if(aopoint[nao[i]].av<                     0.01) fm_top[i]=-1;//下限
		else                                                  fm_top[i]= 0;//中
	}

	if(1==MOD[mod_xh] && fm_top[0]<0){MOD[mod_xh]=0;SetDO(ndo_close[0],1);SetDO(ndo_open[0],0);sd[0]=manu_flag;}//主倒副结束,关主给水电动门
	if(2==MOD[mod_xh] && fm_top[1]<0){MOD[mod_xh]=0;SetDO(ndo_close[1],1);SetDO(ndo_open[1],0);sd[1]=manu_flag;}//副倒主结束,关副给水电动门
	
	for(i=0;i<nao_num;i++)MA[nma[i]]=sd[i];

	if(loop[iloop].nCutWarnxh==loop_display){//0—内环，1—外环
		for(i=0;i<2;i++) for(j=0;j<10;j++)ProcessValue[i][j]=0;
		
		ProcessValue[1][0]=e[1];
		ProcessValue[0][0]=e[0];
		ProcessValue[1][1]=du[1];
		ProcessValue[0][1]=du[0];
		ProcessValue[1][2]=aopoint[nao[1]].av;
		ProcessValue[0][2]=aopoint[nao[0]].av;
		ProcessValue[1][3]=MOD[mod_xh];
		ProcessValue[0][3]=du_tmp;
		ProcessValue[1][4]=cont_ys;
		ProcessValue[0][4]=cont0;
		ProcessValue[0][5]=cont_dgs;
		for(i=0;i<2;i++){
			ProcessValue[i][8]=ddm_top[i];
		    ProcessValue[i][9]=fm_top[i];
		}
		if(1==(short)xz[xz_xh].xz[29]){
			for(i=0;i<2;i++){
				ProcessValue[i][4]=ndo_open[i];
				ProcessValue[i][5]=ndo_close[i];
				ProcessValue[i][6]=ndi_open[i];
				ProcessValue[i][7]=ndi_close[i];
		    }
		}
	}
	mod_1=MOD[mod_xh];
	for(i=0;i<2;i++)ao_1[i]=aopoint[nao[i]].av;
	
	if(ctrl_jc[iloop]<100.0*iloop)            ctrl_jc[iloop]=100.0*iloop;
	else if(ctrl_jc[iloop]>(100.0*iloop+99.0))ctrl_jc[iloop]=100.0*iloop;
	ctrl_jc[iloop]=ctrl_jc[iloop]+1.0;
	aipoint[ai_num-1].av=ctrl_jc[iloop];
}
