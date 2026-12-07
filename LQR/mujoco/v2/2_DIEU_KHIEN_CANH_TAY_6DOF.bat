@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo ===========================================================================
echo  [BUOC 2] MO DIEU KHIEN CANH TAY 6 KHOP + TOA DO XYZ + QUAY TOOL (TU FILE MOI)
echo ===========================================================================
for %%F in (
    "CHAY_MO_PHONG_LQR.bat"
    "CHAY_MO_PHONG_LQR_CHUAN.bat"
    "CHAY_MO_PHONG_LQR_PRO.bat"
    "CHAY_UNG_DUNG_LQR.bat"
    "CHAY_XOAY_THU_6_KHOP.bat"
    "XUAT_SOLIDWORKS_TU_DONG.bat"
    "mo_phong_lqr_robot_6dof.py"
    "mo_phong_lqr_thu_phap_chuan.py"
    "mo_phong_lqr_thu_phap_pro.py"
    "ung_dung_mo_phong_lqr_6dof.py"
    "xoay_thu_6_khop_mujoco.py"
    "HUONG_DAN_SU_DUNG.md.docx"
) do (
    if exist %%F del /f /q %%F >nul 2>&1
)
where python >nul 2>&1
if %errorlevel%==0 (
    set PY_CMD=python
) else (
    set PY_CMD=py -3
)
%PY_CMD% -c "import mujoco, scipy, numpy" >nul 2>&1 || %PY_CMD% -m pip install mujoco scipy numpy
%PY_CMD% dieu_khien_canh_tay_6dof.py
if %errorlevel% neq 0 pause
