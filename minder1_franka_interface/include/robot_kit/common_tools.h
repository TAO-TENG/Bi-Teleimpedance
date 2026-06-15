#ifndef COMMON_TOOLS_H
#define COMMON_TOOLS_H

#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <deque>
#include <fstream>
#include <iostream>
#include <eigen3/Eigen/Dense>
#include <termios.h>
#include <chrono>
//#include <sys/io.h>
#include <sys/stat.h>
#include <sstream>
#include <thread>
#include <mutex>

//将字符串转化为64位hash值
typedef std::uint64_t hash_t;
constexpr hash_t prime = 0x100000001B3ull;
constexpr hash_t basis = 0xCBF29CE484222325ull;
inline constexpr hash_t hashStrUint64(char const* str, hash_t last_value = basis)
{
  return *str ? hashStrUint64(str+1, (*str ^ last_value) * prime) : last_value;
}



/**
* @brief 字符串转时间
* @param std::string
* @return time_t
*/
inline time_t string_dateTime(std::string str)
{
  char *cha = const_cast<char*>(str.data());             // 将string转换成char*。
  tm tm_;                                    // 定义tm结构体。
  int year, month, day, hour, minute, second;// 定义时间的各个int临时变量。
  sscanf(cha, "%d-%d-%d %d:%d:%d", &year, &month, &day, &hour, &minute, &second);// 将string存储的日期时间，转换为int临时变量。
  tm_.tm_year = year - 1900;                 // 年，由于tm结构体存储的是从1900年开始的时间，所以tm_year为int临时变量减去1900。
  tm_.tm_mon = month - 1;                    // 月，由于tm结构体的月份存储范围为0-11，所以tm_mon为int临时变量减去1。
  tm_.tm_mday = day;                         // 日。
  tm_.tm_hour = hour;                        // 时。
  tm_.tm_min = minute;                       // 分。
  tm_.tm_sec = second;                       // 秒。
  tm_.tm_isdst = 0;                          // 非夏令时。
  time_t t_ = mktime(&tm_);                  // 将tm结构体转换成time_t格式。
  return t_;                                 // 返回值。
}


/****************************************读txt文件里的数据***************************************/


inline void createFolders(const char* dir){
  char order[100] = "mkdir -p ";
  strcat(order, dir);
  auto temp = system(order);
}

//对字符串inputString按tag字符分割
inline std::vector<std::string> split(std::string inputString,char tag){
  long length = inputString.length();
  int start=0;//数值起始下标
  std::vector<std::string> line;
  for(int i=0;i<length;i++){
    if(inputString[i] == tag){//遇到tag字符
      std::string sub = inputString.substr(start,i-start);    //取inputString[start]-inputString[i]子串
      line.push_back(sub);//压入向量中
      start =  i+1;
    }else if(i==length-1){
      std::string sub = inputString.substr(start,i-start+1);//最后一个字符没有标点，需单独处理
      line.push_back(sub);//压入向量中
    }
  }
  return line;
}

//将读到的vector<vector<string>>转化为vector<vector<int>>或vector<vector<double>>
inline void strVector_doubleVector(std::vector<std::vector<double>> &doubleData, std::vector<std::vector<std::string>> strData){
  std::vector<std::vector<std::string>>::iterator iter =  strData.begin();
  for(;iter != strData.end();iter++){
    std::vector<std::string> line = *iter;
    std::vector<std::string>::iterator lineiter =  line.begin();
    std::vector<double> intline;
    for(;lineiter != line.end();lineiter++){
      const char *p = lineiter->c_str();
      intline.push_back(atof(p));
    }
    doubleData.push_back(intline);
  }
}

//读取绝对路径为filePath的文件，文件中每行中的数值以tag字符分开
inline std::vector<std::vector<double>> readFile(char tag,std::string filePath){
  std::ifstream fileReader;
  fileReader.open(filePath,std::ios::in);//以只读方式打开
  std::vector<std::vector<std::string>> strData;
  std::vector<std::vector<double>> doubleData;
  while(!fileReader.eof()){//未到文件末尾
    std::string linestring;
    getline(fileReader,linestring);//读取一行
    std::vector<std::string> line = split(linestring,tag);//分割每行,并放在line向量中
    strData.push_back(line);
  }
  strVector_doubleVector(doubleData, strData);
  return doubleData;
}
/***************************************读txt文件里的数据***************************************/

/******************************************按键检测************************************************/
//按键扫描，阻塞型
inline int scanKeyboard()
{
  int in;
  struct termios new_settings;
  struct termios stored_settings;
  tcgetattr(0,&stored_settings);
  new_settings = stored_settings;
  new_settings.c_lflag &= (~ICANON);
  new_settings.c_cc[VTIME] = 0;
  tcgetattr(0,&stored_settings);
  new_settings.c_cc[VMIN] = 1;
  tcsetattr(0,TCSANOW,&new_settings);
  in = getchar();
  tcsetattr(0,TCSANOW,&stored_settings);
  return in;
}

/*******************************************按键检测**********************************************/


class TimerClock
{
public:
  TimerClock()
  {
    update();
  }

  ~TimerClock()
  {
  }

  void update()
  {
    _start = std::chrono::high_resolution_clock::now();
  }
  //获取秒
  double getTimerSecond()
  {
    return getTimerNanoSec() * 1e-9;
  }
  //获取毫秒
  double getTimerMilliSec()
  {
    return getTimerNanoSec() * 1e-6;
  }
  //获取微妙
  double getTimerMicroSec()
  {
    //当前时钟减去开始时钟的count
    return getTimerNanoSec() * 1e-3;
  }

  //获取纳秒
  long long getTimerNanoSec()
  {
    //当前时钟减去开始时钟的count
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::high_resolution_clock::now() - _start).count();
  }
private:
  std::chrono::time_point<std::chrono::high_resolution_clock> _start;
};

/****************************************哔哔响***************************************/
class Beep{
public:
  double beepTime;
  double restTime;
  uint cycNum;
  uint duration;
  int freq;
  bool startFlag;

  TimerClock clock;

  Beep(){
//    startFlag = false;
    cycNum = 0;
    freq = 440;
  }

  static void beep_th(Beep * beep){
    char command[50] = {0};
    sprintf(command, "play -nq -t alsa synth %f sine %d", beep->beepTime, beep->freq);
    while(beep->startFlag && rclcpp::ok() && beep->cycNum>0){
      beep->cycNum = beep->cycNum-1;
//      std::cout << "beep->cycNum " << beep->cycNum << std::endl;
      system(command);
      usleep(static_cast<uint>(beep->restTime * 1000000));
    }
    beep->startFlag = false;
    return;
  }

  void start(double _beepTime,double _restTime, uint _cycNum, double _freq=440){
    if(startFlag) return;
    freq = _freq;
    beepTime = _beepTime;
    restTime = _restTime;
    cycNum = _cycNum;
    duration = (beepTime+restTime)*cycNum;
    startFlag = true;
    std::thread t1 = std::thread(std::bind(&(Beep::beep_th),this));
    t1.detach();
    clock.update();
    return;
  }

  void end(){
    if(clock.getTimerMilliSec() > duration*1000+10){
      startFlag = false;
    }
     return;
  }
};
/****************************************哔哔响***************************************/




struct Record{
public:
  typedef std::shared_ptr<std::ofstream> File_Handle;
  typedef std::chrono::high_resolution_clock Time_Type;
  typedef std::chrono::time_point<Time_Type> Time_Stamp;
  typedef std::vector<std::tuple<File_Handle, std::shared_ptr<std::vector<double>>, std::shared_ptr<Time_Stamp>>> Data_Buffer;
  typedef std::vector<std::tuple<File_Handle, std::shared_ptr<std::string>, std::shared_ptr<Time_Stamp>>> String_Buffer;

  typedef std::deque<std::shared_ptr<Data_Buffer>>  Data_Buffer_Deque;
  typedef std::deque<std::shared_ptr<String_Buffer>> String_Buffer_Deque;

  const Time_Stamp startTime = std::chrono::high_resolution_clock::now();

private:
  std::string dir;
  std::map<std::string, File_Handle> file;
  std::shared_ptr<Data_Buffer> dataBufferPush;
  Data_Buffer_Deque dataBufferSyncDeque;
  std::shared_ptr<String_Buffer> stringBufferPush;
  String_Buffer_Deque stringBufferSyncDeque;
  std::shared_ptr<Time_Stamp> defaultDataTime;


  std::mutex data_mutex;


public:

  Record(std::string _dir, std::string folderName =  "", bool folderTimeStamp = true):  dir(_dir)
  {
    if(dir.back() != '/'){
      dir += "/";
    }
    if(!IsPathExist(dir)){
      throw std::invalid_argument("Constructor for class < Record >, invalid address\n");
      return;
    }
    dir = dir + folderName;
    if(folderTimeStamp){
      dir = dir + "_" + dateTime_string(time(nullptr));
    }
    if(IsFolder(dir)){
      int i = 1;
      std::string dirTmp(dir);
      dirTmp = dirTmp + std::to_string(i);
      while(IsFolder(dirTmp))
      {
        dirTmp = dir + std::to_string(++i);
      }
      dir = dirTmp;
    }
    createFolders(dir.c_str());
    dir = dir + "/";
    dataBufferPush.reset(new Data_Buffer());
    stringBufferPush.reset(new String_Buffer());
    defaultDataTime.reset(new Time_Stamp(Time_Type::now()));

  }

  // 新构造函数：直接使用已存在的路径，不创建文件夹
  Record(std::string _path, bool /*unused*/): dir(_path)
  {
    if(dir.back() != '/'){
      dir += "/";
    }
    if(!IsPathExist(dir)){
      throw std::invalid_argument("Constructor for class < Record >, path does not exist: " + dir + "\n");
      return;
    }
    dataBufferPush.reset(new Data_Buffer());
    stringBufferPush.reset(new String_Buffer());
    defaultDataTime.reset(new Time_Stamp(Time_Type::now()));
  }

  ~Record(){
    // 遍历 map 并刷新每个文件的缓存
    // std::cout << "!!!!!!!!!!!!!!!!!!!!!delete Record and file object" << std::endl;
    fileFlush();
    usleep(1000);
  }

  void fileFlush() {
    for (auto& pair : file) {
      if (pair.second) {  // 确保指针不为空
        pair.second->flush();  // 刷新文件流
      }
    }
  }

  File_Handle addDataFile(std::string fileName)
  {
    std::string fileDir;
    fileDir = dir + fileName + ".txt";
    if(IsFile(fileDir)){
      std::cout << fileDir;
      throw std::invalid_argument("File already exists! \n");
    }
    auto it = file.insert(std::pair<std::string, File_Handle>(fileName, std::make_shared<std::ofstream>(fileDir))).first;
    //    it->second->precision(9);
    return it->second;
  }

  File_Handle findFileHandle(std::string fileName)
  {
    File_Handle fileDir;
    auto it = file.find(fileName);
    if(it != file.end())
    {
      return it->second;
    }else{
      std::cout << "not exist file\n";
      return it->second;
    }
  }

  template <typename T>
  void pushbuiltinTypes(T* singleData, std::shared_ptr<std::vector<double>> dataStream){
    dataStream->push_back(static_cast<double>(*singleData));
  }

  template <typename... T>
  inline bool pushData(File_Handle fileP, const T*... _data){
    Time_Stamp timeStamp = Time_Type::now();
    std::shared_ptr<std::vector<double>> dataStream = std::make_shared<std::vector<double>>();
    int arr[] = {(pushbuiltinTypes(_data,dataStream), 0)...};
    dataBufferPush->push_back(std::make_tuple(fileP, dataStream, std::make_shared<Time_Stamp>(timeStamp)));
    return true;
  }

  template <typename... T>
  inline bool pushData(File_Handle fileP, Time_Stamp timeStamp, const T*... _data){
    std::shared_ptr<std::vector<double>> dataStream = std::make_shared<std::vector<double>>();
    int arr[] = {(pushbuiltinTypes(_data,dataStream), 0)...};
    dataBufferPush->push_back(std::make_tuple(fileP, dataStream, std::make_shared<Time_Stamp>(timeStamp)));
    int i;
    return true;
  }

  template <typename T>
  inline bool pushVector(File_Handle fileP, const std::vector<T>* _data, Time_Stamp timeStamp = Time_Type::now()){
    std::shared_ptr<std::vector<double>> dataStream = std::make_shared<std::vector<double>>(*_data);
    dataBufferPush->push_back(std::make_tuple(fileP, dataStream, std::make_shared<Time_Stamp>(timeStamp)));
    return true;
  }

  template <typename T>
  inline bool pushDeque(File_Handle fileP, const std::deque<T>* _data, Time_Stamp timeStamp = Time_Type::now()){
    std::shared_ptr<std::vector<double>> dataStream = std::make_shared<std::vector<double>>(std::vector<double>{_data->begin(),_data->end()});
    dataBufferPush->push_back(std::make_tuple(fileP, dataStream, std::make_shared<Time_Stamp>(timeStamp)));
    return true;
  }

  template <typename Derived>
  inline bool pushEigen(File_Handle fileP, const Eigen::DenseBase<Derived>* _data, Time_Stamp timeStamp = Time_Type::now()){
    Eigen::Matrix<double, _data->RowsAtCompileTime, _data->ColsAtCompileTime> data = *_data;
    std::shared_ptr<std::vector<double>> dataStream = std::make_shared<std::vector<double>>(data.data(), data.data() + data.cols() * data.rows());
    dataStream->push_back(data.cols());
    dataStream->push_back(data.rows());
    dataBufferPush->push_back(std::make_tuple(fileP, dataStream, std::make_shared<Time_Stamp>(timeStamp)));
    return true;
  }

  inline bool pushString(File_Handle fileP, const std::stringstream* _data, Time_Stamp timeStamp = Time_Type::now()){
    stringBufferPush->push_back(std::make_tuple(fileP, std::make_shared<std::string>(_data->str()), std::make_shared<Time_Stamp>(timeStamp)));
    return true;
  }

  // void synchroData()
  // {
  //
  //   if(!stringBufferPush->empty()){
  //     stringBufferSync = stringBufferPush;
  //     stringBufferPush.reset(new String_Buffer());
  //     for(auto& data: *stringBufferSync) {
  //       *(std::get<0>(data)) << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - startTime).count() << "  " ;
  //       *(std::get<0>(data)) << *(std::get<1>(data));
  //       *(std::get<0>(data)) << std::endl;
  //       std::get<0>(data).reset();
  //       std::get<1>(data).reset();
  //       std::get<2>(data).reset();
  //     }
  //     stringBufferSync.reset();
  //   }
  //
  //
  //   if(!dataBufferPush->empty()){
  //     dataBufferSync = dataBufferPush;
  //     dataBufferPush.reset(new Data_Buffer());
  //     for(auto& data: *dataBufferSync) {
  //       *(std::get<0>(data)) << "time" << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - startTime).count() << "\n" ;
  //       for(auto& singleData: *(std::get<1>(data))){
  //         *(std::get<0>(data)) << singleData << "  ";
  //       }
  //       *(std::get<0>(data)) << std::endl;
  //       std::get<0>(data).reset();
  //       std::get<1>(data).reset();
  //       std::get<2>(data).reset();
  //     }
  //     dataBufferSync.reset();
  //   }
  // }

  static void synchroData(Record * record)
  {
    record->data_mutex.lock();
    auto stringBufferSize = record->stringBufferSyncDeque.size();
    auto dataBufferSize = record->dataBufferSyncDeque.size();
    record->data_mutex.unlock();

    while(stringBufferSize > 0 || dataBufferSize > 0){
      record->data_mutex.lock();
      if(stringBufferSize > 0){
        for(auto& data: *(record->stringBufferSyncDeque[0])) {
          *(std::get<0>(data)) << "time " << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "\n";
          *(std::get<0>(data)) << *(std::get<1>(data));
          std::get<0>(data).reset();
          std::get<1>(data).reset();
          std::get<2>(data).reset();
        }
        record->stringBufferSyncDeque[0].reset();
        record->stringBufferSyncDeque.pop_front();
      }

      if(dataBufferSize > 0){
        for(auto& data: *(record->dataBufferSyncDeque[0])) {
          *(std::get<0>(data)) << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "  " ;
          for(auto& singleData: *(std::get<1>(data))){
            *(std::get<0>(data)) << singleData << "  ";
          }
          *(std::get<0>(data)) << "\n";
          std::get<0>(data).reset();
          std::get<1>(data).reset();
          std::get<2>(data).reset();
        }
        record->dataBufferSyncDeque[0].reset();
        record->dataBufferSyncDeque.pop_front();
      }
      stringBufferSize = record->stringBufferSyncDeque.size();
      dataBufferSize = record->dataBufferSyncDeque.size();
      record->data_mutex.unlock();
    }

  }


  static void synchroDataDiffthread__(Record * record)
  {
    record->data_mutex.lock();
    auto stringBufferSize = record->stringBufferSyncDeque.size();
    auto dataBufferSize = record->dataBufferSyncDeque.size();
    record->data_mutex.unlock();

    while(stringBufferSize > 0 || dataBufferSize > 0){
      record->data_mutex.lock();
      if(stringBufferSize > 0){
        for(auto& data: *(record->stringBufferSyncDeque[0])) {
          *(std::get<0>(data)) << "time " << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "\n";
          *(std::get<0>(data)) << *(std::get<1>(data));
          std::get<0>(data).reset();
          std::get<1>(data).reset();
          std::get<2>(data).reset();
        }
        record->stringBufferSyncDeque[0].reset();
        record->stringBufferSyncDeque.pop_front();
      }

      if(dataBufferSize > 0){
        for(auto& data: *(record->dataBufferSyncDeque[0])) {
          // record->printTuple(data);
          *(std::get<0>(data)) << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "  " ;
          for(auto& singleData: *(std::get<1>(data))){
            *(std::get<0>(data)) << singleData << "  ";
          }
          // *(std::get<0>(data)) << std::endl;
          *(std::get<0>(data)) << "\n";
          std::get<0>(data).reset();
          std::get<1>(data).reset();
          std::get<2>(data).reset();
        }
        record->dataBufferSyncDeque[0].reset();
        record->dataBufferSyncDeque.pop_front();
      }

      stringBufferSize = record->stringBufferSyncDeque.size();
      dataBufferSize = record->dataBufferSyncDeque.size();
      record->data_mutex.unlock();
    }
  }

  //  static void synchroDataDiffthread__(Record * record)
  //  {
  //    if(!record->stringBufferPush->empty()){
  //      record->stringBufferSync = record->stringBufferPush;
  //      record->stringBufferPush.reset(new String_Buffer());
  //      for(auto& data: *record->stringBufferSync) {
  //        *(std::get<0>(data)) << "time" << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "\n" ;
  //        *(std::get<0>(data)) << *(std::get<1>(data));
  //        *(std::get<0>(data)) << std::endl;
  //        std::get<0>(data).reset();
  //        std::get<1>(data).reset();
  //        std::get<2>(data).reset();
  //      }
  //      record->stringBufferSync.reset();
  //    }


  //    if(!record->dataBufferPush->empty()){
  //      record->dataBufferSync = record->dataBufferPush;
  //      record->dataBufferPush.reset(new Data_Buffer());
  //      for(auto& data: *(record->dataBufferSync)) {
  //        *(std::get<0>(data)) << std::chrono::duration_cast<std::chrono::microseconds>(*(std::get<2>(data)) - record->startTime).count() << "  " ;
  //        for(auto& singleData: *(std::get<1>(data))){
  //          *(std::get<0>(data)) << singleData << "  ";
  //        }
  //        *(std::get<0>(data)) << "\n";
  //        std::get<0>(data).reset();
  //        std::get<1>(data).reset();
  //        std::get<2>(data).reset();
  //      }
  //      record->dataBufferSync.reset();
  //    }
  //  }


  void printTuple(const std::tuple<File_Handle, std::shared_ptr<std::vector<double>>, std::shared_ptr<Time_Stamp>>& dataTuple) {
    File_Handle fileHandle;
    std::shared_ptr<std::vector<double>> dataPtr;
    std::shared_ptr<Time_Stamp> timeStampPtr;

    // 解包 tuple
    std::tie(fileHandle, dataPtr, timeStampPtr) = dataTuple;

    // 打印 File_Handle
    std::cout << "File Handle: " << fileHandle << std::endl;

    // 打印 vector<double> 内容
    if (dataPtr) {
      std::cout << "Data: ";
      for (const auto& value : *dataPtr) {
        std::cout << value << " ";
      }
      std::cout << std::endl;
    } else {
      std::cout << "Data: nullptr" << std::endl;
    }

    // // 打印 Time_Stamp
    // if (timeStampPtr) {
    //   std::cout << "Time Stamp: " << *timeStampPtr << std::endl;
    // } else {
    //   std::cout << "Time Stamp: nullptr" << std::endl;
    // }

    std::cout << "-----------------" << std::endl; // 分隔线
  }

  void printDataBuffer(const Data_Buffer& dataBuffer) {
    for (const auto& item : dataBuffer) {
      const auto& [fileHandle, dataVector, timeStamp] = item;

      if (dataVector) {
        std::cout << "  Data: ";
        for (const auto& value : *dataVector) {
          std::cout << value << " ";
        }
        std::cout << "\n";
      } else {
        std::cout << "  Data: nullptr\n";
      }

      if (timeStamp) {
        std::cout << "  " << timeStamp << "\n";
      } else {
        std::cout << "  Time_Stamp: nullptr\n";
      }

    }
  }

  void synchroDataDiffthread()
  {
        {
          std::lock_guard<std::mutex> lock(data_mutex);
          if(!stringBufferPush->empty()){
            stringBufferSyncDeque.push_back(stringBufferPush);
            stringBufferPush.reset(new String_Buffer());
          }

          if(!dataBufferPush->empty()){
            dataBufferSyncDeque.push_back(dataBufferPush);
            // printDataBuffer(*dataBufferPush);
            dataBufferPush.reset(new Data_Buffer());
          }

          if(stringBufferSyncDeque.size() > 1 || dataBufferSyncDeque.size() > 1){
            if(stringBufferSyncDeque.size() > 10 || dataBufferSyncDeque.size() > 10) {
              // std::cout << "data.size " << dataBufferSyncDeque.size() << "  string.size " << stringBufferSyncDeque.size() << std::endl;
            }
            return;
          }
        }

        // data_mutex.unlock();
    std::thread t1 = std::thread(std::bind(&(Record::synchroDataDiffthread__),this));

    //    usleep(10000);
    t1.detach();
    //    t1.join();
  }


  void synchroData()
  {
    {
      std::lock_guard<std::mutex> lock(data_mutex);

      if(!stringBufferPush->empty()){
        stringBufferSyncDeque.push_back(stringBufferPush);
        stringBufferPush.reset(new String_Buffer());
      }
      if(!dataBufferPush->empty()){
        dataBufferSyncDeque.push_back(dataBufferPush);
        // printDataBuffer(*dataBufferPush);
        dataBufferPush.reset(new Data_Buffer());
      }
    }

    std::thread t1 = std::thread(std::bind(&(Record::synchroDataDiffthread__),this));

    //    usleep(10000);
    t1.join();
    fileFlush();

    std::cout << "Data record finished" << std::endl;
    return;
  }



  // 判断是否是有效路径
  bool IsPathExist(const std::string &path) {
    if (access(path.c_str(), 0) == F_OK) {
      return true;
    }
    return false;
  }

  // 判断路径是否是文件
  bool IsFile(const std::string &path) {
    if (!IsPathExist(path)) {
      //      printf("%s:%d %s not exist\n", __FILE__, __LINE__, path.c_str());
      return false;
    }
    struct stat buffer;
    return (stat(path.c_str(), &buffer) == 0 && S_ISREG(buffer.st_mode));
  }

  // 判断路径是否是文件夹
  bool IsFolder(const std::string &path) {
    if (!IsPathExist(path)) {
      return false;
    }
    struct stat buffer;
    return (stat(path.c_str(), &buffer) == 0 && S_ISDIR(buffer.st_mode));
  }

  //时间变量转字符串
  std::string dateTime_string(time_t time)
  {
    tm *tm_ = localtime(&time);
    int year, month, day, hour, minute, second;
    year = tm_->tm_year + 1900;
    month = tm_->tm_mon + 1;
    day = tm_->tm_mday;
    hour = tm_->tm_hour;
    minute = tm_->tm_min;
    second = tm_->tm_sec;
    char yearStr[5], monthStr[3], dayStr[3], hourStr[3], minuteStr[3], secondStr[3];
    sprintf(yearStr, "%d", year);
    sprintf(monthStr, "%d", month);
    sprintf(dayStr, "%d", day);
    sprintf(hourStr, "%d", hour);
    sprintf(minuteStr, "%d", minute);
    if (minuteStr[1] == '\0') {
      minuteStr[2] = '\0';
      minuteStr[1] = minuteStr[0];
      minuteStr[0] = '0';
    }
    sprintf(secondStr, "%d", second);
    if (secondStr[1] == '\0') {
      secondStr[2] = '\0';
      secondStr[1] = secondStr[0];
      secondStr[0] = '0';
    }
    char s[20];
    sprintf(s, "%s_%s_%s_%s_%s_%s", yearStr, monthStr, dayStr, hourStr, minuteStr, secondStr);
    std::string str(s);
    return str;}

};
#endif //COMMON_TOOLS_H
