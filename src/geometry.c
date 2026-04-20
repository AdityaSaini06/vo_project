#include "geometry.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

extern void dgesvd_(const char *jobu, const char *jobvt, const int *m, const int *n,
                    double *a, const int *lda, double *s, double *u,
                    const int *ldu, double *vt, const int *ldvt,
                    double *work, const int *lwork, int *info);

CameraIntrinsics load_intrinsics(const char *path){
    CameraIntrinsics intrinsics;
    FILE *fp=fopen(path,"r");
    if(!fp){
        fprintf(stderr,"Failed to open intrinsics file: %s\n",path);
        exit(EXIT_FAILURE);
    }
    if(fscanf(fp,"%lf %lf %lf %lf",&intrinsics.fx,&intrinsics.fy,
              &intrinsics.cx,&intrinsics.cy)!=4){
        fprintf(stderr,"Invalid intrinsics format in file: %s\n",path);
        fclose(fp);
        exit(EXIT_FAILURE);
    }
    fclose(fp);
    return intrinsics;
}

void save_intrinsics(const CameraIntrinsics *k, const char *path){
    FILE *fp=fopen(path,"w");
    if(!fp){
        fprintf(stderr,"Failed to open intrinsics file: %s\n",path);
        exit(EXIT_FAILURE);
    }
    fprintf(fp,"%lf %lf %lf %lf\n",k->fx,k->fy,k->cx,k->cy);
    fclose(fp);
}

void normalize_points(const Match *matches,
                      const Keypoint *kps1, const Keypoint *kps2,
                      int num_matches, const CameraIntrinsics *K,
                      double *pts1, double *pts2){
    for(int i=0;i<num_matches;i++){
        int idx1=matches[i].idx1;
        int idx2=matches[i].idx2;
        pts1[2*i]  =(kps1[idx1].col-K->cx)/K->fx;
        pts1[2*i+1]=(kps1[idx1].row-K->cy)/K->fy;
        pts2[2*i]  =(kps2[idx2].col-K->cx)/K->fx;
        pts2[2*i+1]=(kps2[idx2].row-K->cy)/K->fy;
    }
}

int compute_essential(const double *pts1, const double *pts2,
                      int num_points, double E[3][3]){
    double *A=malloc(num_points*9*sizeof(double));
    if(!A) return 0;

    for(int i=0;i<num_points;i++){
        double x1=pts1[2*i],   y1=pts1[2*i+1];
        double x2=pts2[2*i],   y2=pts2[2*i+1];
        A[0*num_points+i]=x2*x1;
        A[1*num_points+i]=x2*y1;
        A[2*num_points+i]=x2;
        A[3*num_points+i]=y2*x1;
        A[4*num_points+i]=y2*y1;
        A[5*num_points+i]=y2;
        A[6*num_points+i]=x1;
        A[7*num_points+i]=y1;
        A[8*num_points+i]=1.0;
    }

    int m=num_points, n=9, lda=num_points, ldu=1, ldvt=9, lwork=-1, info;
    double *s  = malloc(9*sizeof(double));
    double *vt = malloc(9*9*sizeof(double));
    double *u  = NULL;
    double work_query;

    if(!s || !vt){
        free(A); free(s); free(vt);
        return 0;
    }

    dgesvd_("N","A",&m,&n,A,&lda,s,u,&ldu,vt,&ldvt,&work_query,&lwork,&info);
    lwork=(int)work_query;
    double *work=malloc(lwork*sizeof(double));
    if(!work){ free(A); free(s); free(vt); return 0; }

    dgesvd_("N","A",&m,&n,A,&lda,s,u,&ldu,vt,&ldvt,work,&lwork,&info);
    free(A);
    free(s);
    free(work);

    if(info!=0){ free(vt); return 0; }

    // extract last row of VT into E
    // VT is column-major: VT[row][col] = vt[col*9 + row]
    // last row of VT = row 8: VT[8][j] = vt[j*9 + 8]
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            E[i][j]=vt[j*9+8 - (2-i)*3];

    // simpler: last row of VT reshaped to 3x3
    // VT row 8 = vt[0*9+8], vt[1*9+8], ..., vt[8*9+8]
    for(int j=0;j<9;j++){
        int row=j/3, col=j%3;
        E[row][col]=vt[j*9+8];
    }

    free(vt);

    // enforce essential matrix structure
    double Ef[9];
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            Ef[i*3+j]=E[i][j];

    double se[3], ue[9], vte[9];
    int m3=3, n3=3, lda3=3, ldu3=3, ldvt3=3, lwork3=-1, info3;
    double wq3;

    dgesvd_("A","A",&m3,&n3,Ef,&lda3,se,ue,&ldu3,vte,&ldvt3,&wq3,&lwork3,&info3);
    lwork3=(int)wq3;
    double *work3=malloc(lwork3*sizeof(double));
    if(!work3) return 0;

    dgesvd_("A","A",&m3,&n3,Ef,&lda3,se,ue,&ldu3,vte,&ldvt3,work3,&lwork3,&info3);
    free(work3);

    if(info3!=0) return 0;

    se[0]=1.0; se[1]=1.0; se[2]=0.0;

    // reconstruct E = U * diag(se) * VT (all column-major)
    // U[i][j] = ue[j*3+i], VT[i][j] = vte[j*3+i]
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++){
            E[i][j]=0.0;
            for(int k=0;k<3;k++)
                E[i][j]+=ue[k*3+i]*se[k]*vte[j*3+k];
        }

    return 1;
}

static int count_inliers(const double E[3][3], const double *pts1,
                          const double *pts2, int num_points, double threshold){
    int count=0;
    for(int i=0;i<num_points;i++){
        double x1=pts1[2*i],   y1=pts1[2*i+1];
        double x2=pts2[2*i],   y2=pts2[2*i+1];

        double p0=E[0][0]*x1+E[0][1]*y1+E[0][2];
        double p1=E[1][0]*x1+E[1][1]*y1+E[1][2];
        double p2=E[2][0]*x1+E[2][1]*y1+E[2][2];

        double q0=E[0][0]*x2+E[1][0]*y2+E[2][0];
        double q1=E[0][1]*x2+E[1][1]*y2+E[2][1];

        double num=x2*p0+y2*p1+p2;
        double den=p0*p0+p1*p1+q0*q0+q1*q1;
        if(den>1e-10 && (num*num/den)<threshold*threshold)
            count++;
    }
    return count;
}

int ransac_essential(const double *pts1, const double *pts2,
                     int num_points, double threshold,
                     int max_iterations, double E[3][3]){
    if(num_points < 8) return 0;

    int best_inliers=0;
    double best_E[3][3]={{0}};
    double sample_pts1[16], sample_pts2[16];

    srand(42);
    for(int iter=0;iter<max_iterations;iter++){
        int indices[8];
        for(int i=0;i<8;i++)
            indices[i]=rand()%num_points;

        for(int i=0;i<8;i++){
            sample_pts1[2*i]  =pts1[2*indices[i]];
            sample_pts1[2*i+1]=pts1[2*indices[i]+1];
            sample_pts2[2*i]  =pts2[2*indices[i]];
            sample_pts2[2*i+1]=pts2[2*indices[i]+1];
        }

        double E_cand[3][3];
        if(!compute_essential(sample_pts1,sample_pts2,8,E_cand))
            continue;

        int inliers=count_inliers(E_cand,pts1,pts2,num_points,threshold);
        if(inliers>best_inliers){
            best_inliers=inliers;
            memcpy(best_E,E_cand,sizeof(best_E));
        }
    }

    if(best_inliers==0) return 0;
    memcpy(E,best_E,sizeof(best_E));
    return best_inliers;
}

int sanity_check(const double R[3][3], const double t[3],
                 int inlier_count, int total_matches){
    if(total_matches==0) return 0;
    double ratio=(double)inlier_count/total_matches;
    if(ratio<0.2){
        fprintf(stderr,"Sanity check failed: inlier ratio %.2f < 0.2\n",ratio);
        return 0;
    }

    double trace=R[0][0]+R[1][1]+R[2][2];
    double cos_theta=(trace-1.0)/2.0;
    if(cos_theta<-1.0) cos_theta=-1.0;
    if(cos_theta> 1.0) cos_theta= 1.0;
    double angle=acos(cos_theta)*180.0/3.14159265;
    if(angle>45.0){
        return 0;
    }

    double tmag=sqrt(t[0]*t[0]+t[1]*t[1]+t[2]*t[2]);
    if(tmag<1e-6){
        fprintf(stderr,"Sanity check failed: translation too small\n");
        return 0;
    }

    return 1;
}

int recover_pose(const double E[3][3],
                 const double *pts1, const double *pts2,
                 int num_points, double R[3][3], double t[3]){

    double Ef[9];
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            Ef[i*3+j]=E[i][j];

    double ue[9], se[3], vte[9];
    int m=3, n=3, lda=3, ldu=3, ldvt=3, lwork=-1, info;
    double wq;
    dgesvd_("A","A",&m,&n,Ef,&lda,se,ue,&ldu,vte,&ldvt,&wq,&lwork,&info);
    lwork=(int)wq;
    double *work=malloc(lwork*sizeof(double));
    if(!work) return 0;
    dgesvd_("A","A",&m,&n,Ef,&lda,se,ue,&ldu,vte,&ldvt,work,&lwork,&info);
    free(work);
    if(info!=0) return 0;

    double W[3][3]={{0,-1,0},{1,0,0},{0,0,1}};

    // read U and VT from column-major LAPACK output
    double U[3][3], VT[3][3];
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++){
            U[i][j]  = ue[j*3+i];
            VT[i][j] = vte[j*3+i];
        }

    // t = third column of U
    double t1[3] = { U[0][2],  U[1][2],  U[2][2]};
    double t2[3] = {-U[0][2], -U[1][2], -U[2][2]};

    double UW[3][3]={0}, R1[3][3]={0};
    double UWT[3][3]={0}, R2[3][3]={0};

    // R1 = U * W * VT
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            for(int k=0;k<3;k++)
                UW[i][j]+=U[i][k]*W[k][j];
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            for(int k=0;k<3;k++)
                R1[i][j]+=UW[i][k]*VT[k][j];

    // R2 = U * W^T * VT
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            for(int k=0;k<3;k++)
                UWT[i][j]+=U[i][k]*W[j][k];
    for(int i=0;i<3;i++)
        for(int j=0;j<3;j++)
            for(int k=0;k<3;k++)
                R2[i][j]+=UWT[i][k]*VT[k][j];

    // cheirality check
    double *Rs[4]={&R1[0][0],&R1[0][0],&R2[0][0],&R2[0][0]};
    double *ts[4]={t1,t2,t1,t2};
    int best=-1, best_count=0;

    for(int c=0;c<4;c++){
        double (*Rc)[3]=(double(*)[3])Rs[c];
        double *tc=ts[c];
        int count=0;
        for(int i=0;i<num_points&&i<50;i++){
            double x1=pts1[2*i], y1=pts1[2*i+1];
            double x2=pts2[2*i];
            double z1=Rc[2][0]*x1+Rc[2][1]*y1+Rc[2][2]+tc[2];
            double z2=x2*(Rc[0][0]*x1+Rc[0][1]*y1+Rc[0][2]+tc[0])
                     -(Rc[2][0]*x1+Rc[2][1]*y1+Rc[2][2]+tc[2]);
            if(z1>0 && z2>0) count++;
        }
        if(count>best_count){
            best_count=count;
            best=c;
        }
    }

    if(best<0) return 0;

    double (*Rbest)[3]=(double(*)[3])Rs[best];
    double *tbest=ts[best];
    for(int i=0;i<3;i++){
        t[i]=tbest[i];
        for(int j=0;j<3;j++)
            R[i][j]=Rbest[i][j];
    }

    return 1;
}