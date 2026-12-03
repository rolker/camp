#include "surveypatterndetails.h"
#include "ui_surveypatterndetails.h"
#include "surveypattern.h"

SurveyPatternDetails::SurveyPatternDetails(QWidget *parent) :
    QWidget(parent),
    ui(new Ui::SurveyPatternDetails),
    updating(false)
{
    ui->setupUi(this);
    ui->alignmentComboBox->addItem("Start");
    ui->alignmentComboBox->addItem("Center");
    ui->alignmentComboBox->addItem("Finish");
}

SurveyPatternDetails::~SurveyPatternDetails()
{
    delete ui;
}

void SurveyPatternDetails::setSurveyPattern(SurveyPattern *surveyPattern)
{
    m_surveyPattern = surveyPattern;
    m_connection = connect(surveyPattern,&SurveyPattern::surveyPatternUpdated,this,&SurveyPatternDetails::onSurveyPatternUpdated);
    ui->startPoint->setWaypoint(surveyPattern->startLocationWaypoint());
    if(surveyPattern->endLocationWaypoint())
        ui->oppositePoint->setWaypoint(surveyPattern->endLocationWaypoint());
#if QT_VERSION < QT_VERSION_CHECK(6, 0, 0)
    // Qt 6 removed QComboBox::setAutoCompletion. The call passes an alignment
    // to a bool setter of a non-editable combo, where it has no effect, so it
    // is only kept on Qt 5 (setCurrentIndex may have been meant).
    ui->alignmentComboBox->setAutoCompletion(surveyPattern->alignment());
#endif
    onSurveyPatternUpdated();
}

void SurveyPatternDetails::onSurveyPatternUpdated()
{
    if(!m_surveyPattern)
        return;
    if(!updating)
    {
        m_updating_ui = true;
        ui->lineSpacingEdit->setText(QString::number(m_surveyPattern->spacing()));
        ui->headingDoubleSpinBox->setValue(m_surveyPattern->direction());
        ui->lineLengthLineEdit->setText(QString::number(m_surveyPattern->lineLength()));
        ui->totalWidthLineEdit->setText(QString::number(m_surveyPattern->totalWidth()));
        m_updating_ui = false;
    }
}

void SurveyPatternDetails::updateSurveyPattern()
{
    if(!m_surveyPattern)
        return;
    updating = true;
    m_surveyPattern->setDirectionAndSpacing(ui->headingDoubleSpinBox->value(),ui->lineSpacingEdit->text().toDouble());
    m_surveyPattern->setLineLength(ui->lineLengthLineEdit->text().toDouble());
    m_surveyPattern->setTotalWidth(ui->totalWidthLineEdit->text().toDouble());
    switch(ui->alignmentComboBox->currentIndex())
    {
        case 0:
            m_surveyPattern->setAlignment(SurveyPattern::Alignment::start);
            break;
        case 1:
            m_surveyPattern->setAlignment(SurveyPattern::Alignment::center);
            break;
        case 2:
            m_surveyPattern->setAlignment(SurveyPattern::Alignment::finish);
            break;
    }
    updating = false;
}

void SurveyPatternDetails::on_headingDoubleSpinBox_valueChanged()
{
    if(!m_updating_ui)
        updateSurveyPattern();
}

void SurveyPatternDetails::on_lineSpacingEdit_editingFinished()
{
    updateSurveyPattern();
}

void SurveyPatternDetails::on_lineLengthLineEdit_editingFinished()
{
    updateSurveyPattern();
}

void SurveyPatternDetails::on_totalWidthLineEdit_editingFinished()
{
    updateSurveyPattern();
}

void SurveyPatternDetails::on_maxSegmentLengthLineEdit_editingFinished()
{
    updateSurveyPattern();
}

void SurveyPatternDetails::on_alignmentComboBox_activated()
{
    updateSurveyPattern();
}
