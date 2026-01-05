#ifndef BASICLOGGING_H
#define BASICLOGGING_H

//#include <QtCoreGlobal>

#ifdef Q_OS_LINUX
#include <QtCore/qlogging.h>
#else
#include <QtMsgHandler>
#endif

#include <QFile>
#include <QTime>
#include <QTextStream>
#include <QStandardPaths>

#define once_run(code) {        \
    static auto tmp = [&](){    \
        code;                   \
        return 0;               \
    }();                        \
    (void)tmp;                  \
}

namespace HoleRecogniseLib_BasicLogging {

    class BasicLogging
    {
    private:
        BasicLogging();
    public:
        static BasicLogging& instance()
        {
            static BasicLogging logging;
            once_run(
                     logging.startLogging();
                        );
            return logging;
        }


        void startLogging();
        static QString getLogFilePath();

    private:
        /*
        BasicLogging* logger;
        void setupLogging(){
            logger = new BasicLogging();
            logger->startLogging();
        }
        */
        void static messageHandlerPointer(QtMsgType type, const QMessageLogContext &context, const QString &msg);
        void static writeMessageToLogFile(QString messageType, QString messageText);

        static QString logFilePath; //Because it is static, it is set in top of .cpp

        void clearLogFileIfTooBig();
        double maxLogFileSize = 50000000; //50mb


    };

}
#endif // BASICLOGGING_H
