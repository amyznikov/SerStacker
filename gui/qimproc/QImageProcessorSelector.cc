/*
 * QImageProcessorSelector.cc
 *
 *  Created on: Feb 20, 2021
 *      Author: amyznikov
 */

#include "QImageProcessorSelector.h"
#include "QImageProcessorsCollection.h"
#include <gui/widgets/style.h>
#include <core/debug.h>


#define ICON_double_arrow_down    ":/qimproc/icons/double-arrow-down"
#define ICON_double_arrow_right   ":/qimproc/icons/double-arrow-right"
#define ICON_move_down            ":/qimproc/icons/move-down"
#define ICON_move_up              ":/qimproc/icons/move-up"
#define ICON_delete               ":/qimproc/icons/delete"
#define ICON_add                  ":/qimproc/icons/add"
#define ICON_rename               ":/qimproc/icons/rename"
#define ICON_copy                 ":/qimproc/icons/copy"
#define ICON_menu                 ":/qimproc/icons/menu"
#define ICON_config               ":/qimproc/icons/config"


QImageProcessorSelector::QImageProcessorSelector(QWidget * parent) :
    Base(parent)
{
  Q_INIT_RESOURCE(qimproc_resources);

  setFrameShape(QFrame::Shape::NoFrame);

//  static const auto createScrollableWrap =
//      [](QWidget * w, QWidget * parent = nullptr) -> QScrollArea* {
//        QScrollArea * scrollArea = new QScrollArea(parent ? parent : w->parentWidget());
//        scrollArea->setWidgetResizable(true);
//        scrollArea->setSizeAdjustPolicy(QAbstractScrollArea::AdjustToContents);
//        scrollArea->setFrameShape(QFrame::NoFrame);
//        scrollArea->setWidget(w);
//        return scrollArea;
//      };

  if( QImageProcessorsCollection::empty() ) {
    QImageProcessorsCollection::load();
  }

  _lv = new QVBoxLayout(this);

  _lv->addWidget(toolbar_ctl = new QToolBar(this));
  toolbar_ctl->setToolButtonStyle(Qt::ToolButtonStyle::ToolButtonIconOnly);
  toolbar_ctl->setIconSize(QSize(16, 16));

  toolbar_ctl->addWidget(enable_ctl = new QCheckBox(this));
  enable_ctl->setToolTip("Enable / Disable image processing");

  toolbar_ctl->addWidget(selector_ctl = new QComboBox(this));
  selector_ctl->setEditable(false);
  selector_ctl->setMinimumContentsLength(12);
  selector_ctl->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);

  toolbar_ctl->addWidget(selectorMenu_ctl = new QToolButton(this));
  selectorMenu_ctl->setIcon(getIcon(ICON_menu));
  selectorMenu_ctl->setToolTip("Popup menu");


  //lv_->addWidget(createScrollableWrap(chain_ctl = new QImageProcessorChainEditor(this), this));
  _lv->addWidget(chain_ctl = new QImageProcessorChainEditor(this));


#if 0
  connect(enable_ctl, &QCheckBox::stateChanged,
      this, &ThisClass::parameterChanged);
#else
  connect(enable_ctl, &QCheckBox::stateChanged,
      this, [this]() {
        if (_current_processor && !enable_ctl->isChecked() ) {
          _current_processor->release_cached_resources();
        }
        Q_EMIT parameterChanged();
      });
#endif

  connect(selectorMenu_ctl, &QToolButton::clicked,
      [this] () {

        QMenu menu;
        QAction * add_processor_action = nullptr;
        QAction * rename_processor_action = nullptr;
        QAction * copy_processor_action = nullptr;
        QAction * delete_processor_action = nullptr;

        menu.addAction(add_processor_action =
            new QAction(getIcon(ICON_add),
                "Add chain ..."));

        if ( _current_processor ) {

          // Depp copy is not implemented yet
          //  menu.addAction(copy_processor_action =
          //    new QAction(getIcon(ICON_copy),
          //      "Add copy ..."));

          menu.addAction(rename_processor_action =
              new QAction(getIcon(ICON_rename),
                  "Rename chain ..."));

          menu.addAction(delete_processor_action =
              new QAction(getIcon(ICON_delete),
                  "Delete chain ..."));
        }


        QAction * selectedAction =
            menu.exec(selectorMenu_ctl->
                mapToGlobal(QPoint(selectorMenu_ctl->width()-4,
                    selectorMenu_ctl->height()-4)));

        if ( selectedAction ) {
          if ( selectedAction == add_processor_action ) {
            addProcessor();
          }
          else if ( selectedAction == copy_processor_action ) {
            addCopyOfCurrentProcessor();
          }
          else if ( selectedAction == rename_processor_action ) {
            renameCurrentProcessor();
          }
          else if ( selectedAction == delete_processor_action ) {
            deleteCurrentProcessor();
          }
        }

      });


  connect(selector_ctl, SIGNAL(currentIndexChanged(int)),
      this, SLOT(onProcessorSelectorCurrentIndexChanged(int)) );

  connect(chain_ctl, &QImageProcessorChainEditor::parameterChanged,
      [this]() {

        if ( enable_ctl->isChecked() ) {
          Q_EMIT parameterChanged();
        }

        const c_image_processor::sptr & processor = chain_ctl->currentProcessor();
        if ( processor ) {
          processor->save();
        }

      });

  const QList<QAction*> chain_ctl_actions = chain_ctl->actions();
  for( QAction *action : chain_ctl_actions ) {
    toolbar_ctl->addAction(action);
  }

  updateControls();
}

c_image_processor::sptr QImageProcessorSelector::currentProcessor() const
{
  return enable_ctl->isChecked() ? _current_processor : nullptr;
}

QString QImageProcessorSelector::selectedProcessor() const
{
  return selector_ctl->currentText();
}

void QImageProcessorSelector::setSelectedProcessor(const QString & name)
{
  const int index =
      selector_ctl->findText(name);

  if ( index >= 0 ) {
    selector_ctl->setCurrentIndex(index);
  }
}


bool QImageProcessorSelector::imageProcessingEnabled() const
{
  return enable_ctl->isChecked();
}

void QImageProcessorSelector::onupdatecontrols()
{
  selector_ctl->clear();

  for ( size_t i = 0, n = QImageProcessorsCollection::size(); i < n; ++i ) {
    const c_image_processor::sptr & processor = QImageProcessorsCollection::item(i);
    if ( processor ) {
      selector_ctl->addItem(processor->cname(), QVariant((int) (i)));
      selector_ctl->setItemData(i, processor->cfilename(), Qt::ToolTipRole);
    }
  }

  if ( selector_ctl->count() > 0 ) {

    if ( !_current_processor ) {
      selector_ctl->setCurrentIndex(0);
    }
    else {
      const int index = selector_ctl->findText(_current_processor->cname());
      selector_ctl->setCurrentIndex(index >= 0 ? index : 0);
    }
  }

  setEnabled(true);

  updatecurrentprocessor();
}

void QImageProcessorSelector::onProcessorSelectorCurrentIndexChanged(int)
{
  if ( !updatingControls() ) {
    updatecurrentprocessor();
    if ( enable_ctl->isChecked() ) {
      Q_EMIT parameterChanged();
    }
  }
}

void QImageProcessorSelector::updatecurrentprocessor()
{
  c_image_processor::sptr selected_processor;

  if( !QImageProcessorsCollection::empty() ) {

    QString processorName = selector_ctl->currentText();
    if ( !processorName.isEmpty() ) {
      const int pos = QImageProcessorsCollection::indexof(processorName);
      if ( pos >= 0 ) {
        selected_processor = QImageProcessorsCollection::item(pos);
      }
    }
  }

  if ( _current_processor != selected_processor  ) {
    _current_processor = selected_processor;
  }

  if ( _current_processor != chain_ctl->currentProcessor() ) {
    chain_ctl->setCurrentProcessor(_current_processor);
  }
}

void QImageProcessorSelector::addProcessor()
{
  while ( 42 ) {

    const QString processorName =
        QInputDialog::getText(this,
            "Add image processor...",
            "Processor name:",
            QLineEdit::EchoMode::Normal);

    if ( processorName.isEmpty() ) {
      return;
    }


    if ( QImageProcessorsCollection::indexof(processorName) >=0 ) {
      QMessageBox::warning(this, "ERROR", "Processor with this name is already exists.\n"
          "Enter another name.");
      continue;
    }

    c_image_processor::sptr processor =
        c_image_processor::create(processorName.toStdString());

    if ( !processor ) {
      QMessageBox::critical(this, "FATAL ERROR", "Unexpected error:\n"
          "c_image_processor::create() fails.");
      return;
    }

    QImageProcessorsCollection::add(_current_processor = processor);
    _current_processor->save();
    updateControls();

    return;
  }

}

void QImageProcessorSelector::deleteCurrentProcessor()
{
  if ( !_current_processor ) {
    return;
  }

  const int reply = QMessageBox::question(this,
      "Confirmation required",
      QString("Are you sure to deletec current processor '%1' ?").
          arg(_current_processor->cname()),
      QMessageBox::Yes | QMessageBox::No);


  if ( reply != QMessageBox::Yes ) {
    return;
  }

  const int pos = QImageProcessorsCollection::indexof(_current_processor);
  if( pos < 0 ) {
    return;
  }

  QImageProcessorsCollection::remove_at(pos);

  if ( !_current_processor->filename().empty() ) {

    if ( QFile::exists(_current_processor->cfilename()) ) {

      if ( !QFile::remove(_current_processor->cfilename()) ) {

        QMessageBox::warning(this, "WARNING",
            QString("Failed to remove the file from disk:\n"
                "%1\n"
                "Check the path and file protection."));
      }
    }
  }

  _current_processor.reset();
  updateControls();
}

void QImageProcessorSelector::renameCurrentProcessor()
{
  if ( !_current_processor ) {
    return;
  }

  QString processorName = _current_processor->cname();

  while ( 42 ) {

    processorName =
        QInputDialog::getText(this,
            "Rename current processor...",
            "New processor name:",
            QLineEdit::EchoMode::Normal,
            processorName);

    if ( processorName.isEmpty() || processorName.compare(_current_processor->cname()) == 0 ) {
      return;
    }

    if ( !QImageProcessorsCollection::empty() ) {
      if ( QImageProcessorsCollection::indexof(processorName) >=0 ) {
        QMessageBox::warning(this, "ERROR", "Processor with this name is already exists.\n"
            "Enter another name.");
        continue;
      }
    }

    _current_processor->set_name(processorName.toStdString());

    if ( !_current_processor->filename().empty() ) {

      QFile::remove(_current_processor->cfilename());

      const QString abspath = QFileInfo(_current_processor->cfilename()).absolutePath();
      if ( !abspath.isEmpty() ) {
        _current_processor->set_filename(QString("%1/%2.cfg").arg(abspath).arg(processorName).toStdString());
      }
    }

    _current_processor->save();

    updateControls();

    return;
  }

}

void QImageProcessorSelector::addCopyOfCurrentProcessor()
{
  // not implemented yet
}


///////////////////////////////////////////////////////////////////////////////////////////////////

