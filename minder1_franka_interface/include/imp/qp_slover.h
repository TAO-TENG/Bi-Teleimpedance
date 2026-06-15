#ifndef QP_SLOVER
#define QP_SLOVER

#include <Eigen/Dense>
#include <math.h>
#include <iostream>
#include <assert.h>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <qpOASES.hpp>
#include <mutex>

using namespace qpOASES;

struct QP_Param{
  //  SQProblem qp;
  Options options;
  Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> A_M;
  real_t* H;
  real_t* g;
  real_t* A;
  real_t* lb;
  real_t* ub;
  real_t* lbA;
  real_t* ubA;
  real_t* opt;
  int filureNum = 0;
  size_t index;
  size_t index2;
  Eigen::Matrix<bool,Eigen::Dynamic,1> activeFlag;
  Eigen::Matrix<double,6,1> opt_M;
  int_t nWSR;
  real_t cputTime;
  size_t N;
  size_t M;

  QP_Param(size_t _N,size_t _M){
    options.setToReliable();
//    options.setToFast();
    options.printLevel = PrintLevel::PL_LOW;

//    options.terminationTolerance = 1;
    N = _N;
    M = _M;
    A_M.resize(N,M);
    activeFlag.resize(N,1);


    H = new real_t[M*M];
    g = new real_t[M];
    A = new real_t[N*M];
    lb = new real_t[M];
    ub = new real_t[M];
    lbA = new real_t[N];
    ubA = new real_t[N];
    opt = new real_t[M];

    A_M.fill(0);
    std::fill(H, H+M*M, 0);
    for (size_t i = 0;i<M;i++) {
      H[i*M + i] = 1;
    }
    std::fill(g, g+M, 0);
    std::fill(A, A+M*N, 0);
    std::fill(lb, lb+M, -10000);
    std::fill(ub, ub+M, 10000);
    std::fill(lbA, lbA+N, -10000);
    std::fill(ubA, ubA+N, 10000);

    index = 0;
    index2 = 0;
    activeFlag.fill(false);
    nWSR = 1000;
    cputTime = 0.05;

  }


  ~QP_Param(){
    delete H;
    delete g;
    delete A;
    delete lb;
    delete ub;
    delete lbA;
    delete ubA;
    delete opt;
  }

  void setMin(const Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic> _H, const Eigen::Matrix<double,Eigen::Dynamic,1> _g){
    if(_H.cols() == M && _H.rows() == M && _g.rows() == M){
      Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic>>(H, _H.rows(), _H.cols()) = _H;
      Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,1>>(g, _g.rows(), _g.cols()) = _g;
    }
  }

  void addST(double value, const int n = -1){

    if(n>=0 && n<M){
      lb[n] = -value;
      ub[n] = value;
    }else{
      if(index2 < M){
        lb[index2] = -value;
        ub[index2] = value;
        ++index2;
      }else{
        std::cout << "&&&&&&&&&&&&&&& VFC_MSI_QP::addConstraintPlane()  Out of set dimensionn &&&&&&&&&&&&&&&\n";
      }
    }
  }

  void addST(double value_n, double value_p, const int n = -1){

    if(n>=0 && n<M){
      lb[n] = value_n;
      ub[n] = value_p;
    }else{
      if(index2 < M){
        lb[index2] = value_n;
        ub[index2] = value_p;
        ++index2;
      }else{
        std::cout << "&&&&&&&&&&&&&&& VFC_MSI_QP::addConstraintPlane()  Out of set dimensionn &&&&&&&&&&&&&&&\n";
      }
    }
  }

  void addST(const Eigen::Matrix<double,Eigen::Dynamic,1> Ai, const double _lbA, const double _ubA = DBL_MAX, const int n = -1){
    if(Ai.rows() != M) return;
    if(n>=0 && n<N){
      if(activeFlag(index) == true){
        std::cout << "&&&&&&&&&&&&&&& VFC_MSI_QP::addConstraintPlane()  The constraint plane is overwritten &&&&&&&&&&&&&&&\n";
      }
      A_M.row(n) = Ai;
      for (int i=0;i<M;++i) {
        A[M*n+i] = Ai[i];
      }
      lbA[n] = _lbA;
      ubA[n] = _ubA;
    }else{
      while(index < N && activeFlag(index) == true){
        ++index;
      }
      if(index < N){
        A_M.row(index) = Ai;
        lbA[index] = _lbA;
        ubA[index] = _ubA;
        activeFlag(index) = true;
        ++index;
      }else{
        std::cout << "&&&&&&&&&&&&&&& VFC_MSI_QP::addConstraintPlane()  Out of set dimensionn &&&&&&&&&&&&&&&\n";
      }
    }
  }


  void assignment(QP_Param& p){
    options = p.options;
    A_M = p.A_M;
    memcpy(H, p.H, M * M * sizeof(real_t));
    memcpy(g, p.g, M * sizeof(real_t));
    memcpy(A, p.A, M*N * sizeof(real_t));
    memcpy(lb, p.lb, M * sizeof(real_t));
    memcpy(ub, p.ub, M * sizeof(real_t));
    memcpy(lbA, p.lbA, N * sizeof(real_t));
    memcpy(ubA, p.ubA, N * sizeof(real_t));
    index = p.index;
    index2 = p.index2;
    activeFlag = p.activeFlag;
    nWSR = p.nWSR;
    cputTime = p.cputTime;
    nWSR = 1000;
  }


  void reset(){
    A_M.fill(0);
    std::fill(H, H+M*M, 0);
    for (size_t i = 0;i<M;i++) {
      H[i*M + i] = 1;
    }
    std::fill(g, g+M, 0);
    std::fill(A, A+M*N, 0);
    std::fill(lb, lb+M, -10000);
    std::fill(ub, ub+M, 10000);
    std::fill(lbA, lbA+N, -10000);
    std::fill(ubA, ubA+N, 10000);
    index = 0;
    index2 = 0;
    nWSR = 1000;
    activeFlag.fill(false);
  }

  void cout(std::stringstream& dataStream){
    dataStream << "opt  " << opt_M.transpose() << std::endl;
    dataStream <<  "cputTime  " << cputTime*1.0e6 <<std::endl;
    dataStream <<  "nWSR  " << nWSR <<std::endl;

    dataStream << "H  " <<std::endl;
    for (int i=0;i < M*M;++i){
      dataStream << H[i] << ", ";
      if(i%N == M-1) dataStream<<std::endl;
    }
    dataStream<<std::endl;

    dataStream << "g  " <<std::endl;
    for (int i=0;i < M;++i){
      dataStream << g[i] << ", ";
    }
    dataStream<<std::endl;

    dataStream << "A  " <<std::endl;
    for (int i=0;i < N*M;++i){
      dataStream << A[i] << ", ";
      if(i%N == M-1) dataStream<<std::endl;
    }
    dataStream<<std::endl;

    dataStream << "ubA  " <<std::endl;
    for (int i=0;i < N;++i){
      dataStream << ubA[i] << ", ";
    }
    dataStream<<std::endl;

    dataStream << "lbA  " <<std::endl;
    for (int i=0;i < N;++i){
      dataStream << lbA[i] << ", ";
    }
    dataStream<<std::endl;

    dataStream << "lb  " <<std::endl;
    for (int i=0;i < M;++i){
      dataStream << lb[i] << ", ";
    }
    dataStream<<std::endl;

    dataStream << "ub  " <<std::endl;
    for (int i=0;i < M;++i){
      dataStream << ub[i] << ", ";
    }
    dataStream<<std::endl;
  }

};


struct QP_Slover{

  int filureNum = 0;

  size_t N;
  size_t M;
//  SQProblem qp;

  QP_Slover(size_t _N, size_t _M){
    N = _N;
    M = _M;
  }

  Eigen::Matrix<double,Eigen::Dynamic,1> slover(SQProblem& qp, QP_Param& p){
//    assignment(p);
    Eigen::Map<Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>>(p.A, p.A_M.rows(), p.A_M.cols()) = p.A_M;
    p.nWSR = 1000;

    //    SQProblem qp(M, N, HessianType::HST_POSDEF);
        qp.setOptions(p.options);

        if(!qp.isInitialised()){
          qp.init(p.H,p.g,p.A,p.lb,p.ub,p.lbA,p.ubA,p.nWSR,&p.cputTime);
        }else{
          qp.hotstart(p.H,p.g,p.A,p.lb,p.ub,p.lbA,p.ubA,p.nWSR,&p.cputTime);
        }

        qp.getPrimalSolution(p.opt);

          if(!qp.isInitialised() || !qp.isSolved()){
            std::cout << "&&&&&&&&&&&&&&&& VFC_MSI_QP::slover() slover filaure &&&&&&&&&&&&&&&&" << std::endl;

              filureNum++;
              if(filureNum > 5){
                rclcpp::shutdown();
              }
              std::cout << "***********************************************************************\n";

              std::cout << "opt  " << p.opt_M.transpose() << std::endl;
              printf( "CPU time:  %.3f microseconds\n", p.cputTime*1.0e6 );
               std::cout <<  "nWSR  " << p.nWSR <<std::endl;

              std::cout << "H" <<std::endl;
              for (int i=0;i < M*M;++i){
                std::cout << p.H[i] << ", ";
                if(i%N == M-1) std::cout<<std::endl;
              }
              std::cout<<std::endl;

              std::cout << "g" <<std::endl;
              for (int i=0;i < M;++i){
                std::cout << p.g[i] << ", ";
              }
              std::cout<<std::endl;

              std::cout << "A" <<std::endl;
              for (int i=0;i < N*M;++i){
                std::cout << p.A[i] << ", ";
                if(i%N == M-1) std::cout<<std::endl;
              }
              std::cout<<std::endl;

              std::cout << "ubA" <<std::endl;
              for (int i=0;i < N;++i){
                std::cout << p.ubA[i] << ", ";
              }
              std::cout<<std::endl;

              std::cout << "lbA" <<std::endl;
              for (int i=0;i < N;++i){
                std::cout << p.lbA[i] << ", ";
              }
              std::cout<<std::endl;

              std::cout << "lb" <<std::endl;
              for (int i=0;i < M;++i){
                std::cout << p.lb[i] << ", ";
              }
              std::cout<<std::endl;

              std::cout << "ub" <<std::endl;
              for (int i=0;i < M;++i){
                std::cout << p.ub[i] << ", ";
              }
              std::cout<<std::endl;
          }else{
            for (int i=0;i<p.opt_M.rows();++i) {
              p.opt_M[i] = p.opt[i];
            }
            filureNum = 0;
          }

    return p.opt_M;
  }
};



#endif // QP_SLOVER
