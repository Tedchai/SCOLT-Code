//fzloop[fzhl].fz[i][j]:fzhl¡ª¡ªfuzzy¿ØÖÆÆ÷µÄÐòºÅ£¬i¡ª¡ªÆ«²îe·ÖÓòÐòºÅ0-4£¬j¡ª¡ªÆ«²î±ä»¯·ÖÓòÐòºÅ0-6
#include "proj.h"
float fuzzy(short fzhl,float e,float de)
{
	float e_abs,e_fh,du;
	float ebj[6],debj[3];//e0,e1,e2,e3,de0,de1,de2
	short i;
    
	e_abs=fabs(e);
	if(e>0.0000001)	     e_fh= 1.0;
	else if(e<-0.0000001)e_fh=-1.0;
	else	    		 e_fh= 0.0;
	de=de*e_fh;
	for(i=0;i<5;i++)	ebj[i]=fzloop[fzhl].fzst[i];
	for(i=0;i<3;i++)	debj[i]=fzloop[fzhl].fzst[i+5];
	ebj[5]=10000000.0;
	du=0.0;
	for(i=0;i<5;i++){
		if((ebj[i]<=e_abs)&&(e_abs<ebj[i+1])){
			if(de<-debj[2])		du=fzloop[fzhl].fz[i][0];
			else if(de<-debj[1])du=fzloop[fzhl].fz[i][1];
			else if(de<-debj[0])du=fzloop[fzhl].fz[i][2];
			else if(de< debj[0])du=fzloop[fzhl].fz[i][3];
			else if(de< debj[1])du=fzloop[fzhl].fz[i][4];
			else if(de< debj[2])du=fzloop[fzhl].fz[i][5];
			else			    du=fzloop[fzhl].fz[i][6];
		}
	}
	du=e_fh*du*fzloop[fzhl].fzst[9];
	return(du);
}

