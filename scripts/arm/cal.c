#include <pthread.h>
#include <stdio.h>
#include <time.h>
static double now(){struct timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return t.tv_sec+1e-9*t.tv_nsec;}
static double el[8];
static void*w(void*a){double t=now();volatile double x=0;for(long i=0;i<400000000;++i)x+=i;el[(long)a]=now()-t;return 0;}
int main(){for(int k=1;k<=6;k+=(k<2?1:2)){pthread_t p[8];for(long i=0;i<k;++i)pthread_create(p+i,0,w,(void*)i);double s=0;for(int i=0;i<k;++i)pthread_join(p[i],0),s+=el[i];printf("%d threads %.2f s | ",k,s/k);}
 double a=now(),b=a,m=0;while(b-a<1){double c=now();if(c-b>m)m=c-b;b=c;}printf("longest pause %.1f ms\n",1e3*m);}
