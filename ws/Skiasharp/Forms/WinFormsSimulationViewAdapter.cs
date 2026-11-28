using System;
using System.Drawing;
using System.Windows.Forms;
using WarehouseGridSimulation.Skia.UI.Presentation;

namespace WarehouseGridSimulation.Skia.Forms
{
    /// <summary>
    /// 将无界面呈现状态适配到 WinForms 控件。
    /// </summary>
    internal sealed class WinFormsSimulationViewAdapter : ISingleRobotView, IMultiRobotView, IUserNotificationSink
    {
        private readonly Form _owner;
        private readonly Label _singleStatusLabel;
        private readonly Button _startNavigationButton;
        private readonly ComboBox _algorithmComboBox;
        private readonly Label _multiStatusLabel;

        public WinFormsSimulationViewAdapter(Form owner, Label singleStatusLabel, Button startNavigationButton, ComboBox algorithmComboBox, Label multiStatusLabel)
        {
            // 初始化 WinForms 控件适配器。
            // owner: MessageBox 所属窗体；singleStatusLabel: 单机状态标签；startNavigationButton: 单机启动按钮；algorithmComboBox: 单机算法下拉框；multiStatusLabel: 多机状态标签。
            _owner = owner;
            _singleStatusLabel = singleStatusLabel;
            _startNavigationButton = startNavigationButton;
            _algorithmComboBox = algorithmComboBox;
            _multiStatusLabel = multiStatusLabel;
        }

        public void ShowStatus(UiStatus status)
        {
            // 兼容单机和多机视图时将状态同步到对应标签。
            // status: 要显示的状态文本与语义色调。
            SetLabelStatus(_singleStatusLabel, status);
        }

        void IMultiRobotView.ShowStatus(UiStatus status)
        {
            // 将多机状态同步到专属标签。
            // status: 要显示的状态文本与语义色调。
            SetLabelStatus(_multiStatusLabel, status);
        }

        public void SetNavigationControlsEnabled(bool startNavigationEnabled, bool algorithmSelectionEnabled)
        {
            // 设置单机导航相关控件的可用状态。
            // startNavigationEnabled: 启动导航按钮是否可用；algorithmSelectionEnabled: 算法下拉框是否可用。
            InvokeSafely(() =>
            {
                if (_startNavigationButton != null) _startNavigationButton.Enabled = startNavigationEnabled;
                if (_algorithmComboBox != null) _algorithmComboBox.Enabled = algorithmSelectionEnabled;
            });
        }

        public void Show(UiNotification notification)
        {
            // 使用当前窗体显示由业务层发布的模态通知。
            // notification: 通知正文、标题和严重级别。
            InvokeSafely(() => MessageBox.Show(_owner, notification.Message, notification.Title, MessageBoxButtons.OK, notification.Severity == UiNotificationSeverity.Warning ? MessageBoxIcon.Warning : MessageBoxIcon.Information));
        }

        private void SetLabelStatus(Label label, UiStatus status)
        {
            // 安全更新标签文本和由语义色调映射的前景色。
            // label: 目标标签；status: 状态文本与语义色调。
            InvokeSafely(() =>
            {
                if (label == null) return;
                label.Text = status.Text;
                label.ForeColor = status.Tone switch
                {
                    UiStatusTone.Info => Color.FromArgb(0, 110, 220),
                    UiStatusTone.Success => Color.FromArgb(40, 160, 80),
                    UiStatusTone.Warning => Color.FromArgb(200, 80, 40),
                    UiStatusTone.Error => Color.FromArgb(220, 40, 40),
                    _ => Color.FromArgb(120, 130, 140)
                };
            });
        }

        private void InvokeSafely(Action action)
        {
            // 在 UI 线程安全执行控件更新并忽略窗体关闭过程的回调。
            // action: 要在 UI 线程执行的控件操作。
            if (_owner == null || _owner.IsDisposed || _owner.Disposing) return;
            if (_owner.InvokeRequired)
            {
                try { _owner.BeginInvoke(action); } catch { }
                return;
            }
            action();
        }
    }
}
