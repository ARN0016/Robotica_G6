/********************************************************************************
** Form generated from reading UI file 'mainUI.ui'
**
** Created by: Qt User Interface Compiler version 6.10.2
**
** WARNING! All changes made in this file will be lost when recompiling UI file!
********************************************************************************/

#ifndef UI_MAINUI_H
#define UI_MAINUI_H

#include <QtCore/QVariant>
#include <QtWidgets/QApplication>
#include <QtWidgets/QFrame>
#include <QtWidgets/QLabel>
#include <QtWidgets/QWidget>

QT_BEGIN_NAMESPACE

class Ui_guiDlg
{
public:
    QFrame *frame;
    QLabel *label;
    QFrame *frame_2;

    void setupUi(QWidget *guiDlg)
    {
        if (guiDlg->objectName().isEmpty())
            guiDlg->setObjectName("guiDlg");
        guiDlg->resize(1210, 420);
        frame = new QFrame(guiDlg);
        frame->setObjectName("frame");
        frame->setGeometry(QRect(0, 10, 400, 400));
        frame->setFrameShape(QFrame::StyledPanel);
        frame->setFrameShadow(QFrame::Raised);
        frame->setMidLineWidth(15);
        label = new QLabel(guiDlg);
        label->setObjectName("label");
        label->setGeometry(QRect(800, 10, 400, 400));
        label->setMidLineWidth(2);
        label->setAlignment(Qt::AlignCenter);
        frame_2 = new QFrame(guiDlg);
        frame_2->setObjectName("frame_2");
        frame_2->setGeometry(QRect(400, 10, 400, 400));
        frame_2->setFrameShape(QFrame::StyledPanel);
        frame_2->setFrameShadow(QFrame::Raised);
        frame_2->setMidLineWidth(15);

        retranslateUi(guiDlg);

        QMetaObject::connectSlotsByName(guiDlg);
    } // setupUi

    void retranslateUi(QWidget *guiDlg)
    {
        guiDlg->setWindowTitle(QCoreApplication::translate("guiDlg", "localiser", nullptr));
        label->setText(QCoreApplication::translate("guiDlg", "TextLabel", nullptr));
    } // retranslateUi

};

namespace Ui {
    class guiDlg: public Ui_guiDlg {};
} // namespace Ui

QT_END_NAMESPACE

#endif // UI_MAINUI_H
