#include "basiclogging.h"
#include <QDebug>
#include <QDir>
using namespace HoleRecogniseLib_BasicLogging;
QString BasicLogging::logFilePath =  "LogFile_Support.txt";

BasicLogging::BasicLogging()
{
}


void BasicLogging::startLogging(){
   // QDir logFileFolder (QStandardPaths::writableLocation(QStandardPaths::AppDataLocation));
     QDir logFileFolder (QStandardPaths::writableLocation(QStandardPaths::DesktopLocation));
    if(!logFileFolder.exists())
        logFileFolder.mkpath(logFileFolder.absolutePath());

    logFilePath = logFileFolder.absolutePath() + "/zylLog/" + logFilePath;
    qDebug( )<< "BasicLogging::BasicLogging. LogfilePath: " << logFilePath;
    qInstallMessageHandler(messageHandlerPointer);
    clearLogFileIfTooBig();
}

QString BasicLogging::getLogFilePath()
{
    return logFilePath;
}

void BasicLogging::messageHandlerPointer(QtMsgType type, const QMessageLogContext &context, const QString &msg){
    Q_UNUSED(context)

    QByteArray localMsg = msg.toLocal8Bit();
      switch (type) {
      case QtDebugMsg:
          fprintf(stderr, "Debug: %s\n", localMsg.constData());
          writeMessageToLogFile("QDebug", localMsg.constData());
          break;
      case QtWarningMsg:
          fprintf(stderr, "Warning: %s\n", localMsg.constData());
          writeMessageToLogFile("QWarning", localMsg.constData());
          break;
      case QtCriticalMsg:
          fprintf(stderr, "Critical: %s\n", localMsg.constData());
          writeMessageToLogFile("QCritical", localMsg.constData());
          break;
      case QtFatalMsg:
          fprintf(stderr, "Fatal: %s\n", localMsg.constData());
          writeMessageToLogFile("QFatal", localMsg.constData());
          abort();
      }
}

void BasicLogging::writeMessageToLogFile(QString messageType, QString messageText){
    QTime time = QTime::currentTime();
    QString formattedTime = time.toString("hh:mm:ss.zzz");

    QString fullLogMessage = QString("%1 %2: %3").arg(formattedTime, messageType, messageText);
    QFile logFile(logFilePath);
    if(logFile.open(QIODevice::WriteOnly | QIODevice::Append))
    {
        QTextStream textStream(&logFile);
        textStream << fullLogMessage << "\n";
        logFile.close();
    }
}

void BasicLogging::clearLogFileIfTooBig(){
    QFile logFile(logFilePath);
    if(!logFile.exists()) return;

    if(logFile.size() > maxLogFileSize){
        logFile.remove();
    }
}

