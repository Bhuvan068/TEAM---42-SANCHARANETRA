import { useCallback, useEffect, useState } from 'react';
import { useTranslation } from 'react-i18next';
import { apiRequest, loginRequest, voiceRequest } from './api';

const onboardingSteps = ['step1', 'step2', 'step3', 'step4', 'step5'];

function App() {
  const { t, i18n } = useTranslation();

  const [token, setToken] = useState(() => sessionStorage.getItem('gcs-token'));
  const [user, setUser] = useState(null);
  const [username, setUsername] = useState('');
  const [password, setPassword] = useState('');
  const [error, setError] = useState('');
  const [notice, setNotice] = useState('');
  const [data, setData] = useState(null);
  const [users, setUsers] = useState([]);
  const [loading, setLoading] = useState(false);
  const [usersLoading, setUsersLoading] = useState(false);
  const [backendOnline, setBackendOnline] = useState(false);
  const [showOnboarding, setShowOnboarding] = useState(false);
  const [step, setStep] = useState(0);
  const [alertVisible, setAlertVisible] = useState(false);
  const [activeTab, setActiveTab] = useState('dashboard');

  const changeLanguage = (language) => {
    i18n.changeLanguage(language);
    localStorage.setItem('gcs-language', language);
  };

  const logout = () => {
    sessionStorage.removeItem('gcs-token');
    setToken(null);
    setUser(null);
    setData(null);
    setUsers([]);
    setPassword('');
    setError('');
    setNotice('');
  };

  const loadDashboard = useCallback(async (activeToken, activeUser) => {
    if (!activeToken || !activeUser) return;

    let endpoint = '/api/operator/dashboard';

    if (activeUser.role === 'commander') {
      endpoint = '/api/commander/missions';
    } else if (activeUser.role === 'admin') {
      endpoint = '/api/admin/audit';
    }

    setLoading(true);
    setError('');

    try {
      const result = await apiRequest(endpoint, activeToken);
      setData(result);
      setBackendOnline(true);
    } catch (err) {
      setError(err.status === 403 ? t('accessDenied') : err.message);
      if (err.status === 401) logout();
    } finally {
      setLoading(false);
    }
  }, [t]);

  const loadUsers = useCallback(async () => {
    if (!token || user?.role !== 'admin') return;

    setUsersLoading(true);
    setError('');

    try {
      const result = await apiRequest('/api/admin/users', token);
      setUsers(Array.isArray(result) ? result : result.users || []);
      setBackendOnline(true);
    } catch (err) {
      setError(err.status === 403 ? t('accessDenied') : err.message);
      if (err.status === 401) logout();
    } finally {
      setUsersLoading(false);
    }
  }, [token, user, t]);

  useEffect(() => {
    let active = true;

    async function restoreSession() {
      try {
        const health = await fetch('http://127.0.0.1:8000/api/health');
        if (active) setBackendOnline(health.ok);
      } catch {
        if (active) setBackendOnline(false);
      }

      if (!token) return;

      try {
        const profile = await apiRequest('/api/auth/me', token);
        if (!active) return;

        setUser(profile);
        setActiveTab(profile.role === 'admin' ? 'audit' : 'dashboard');
        await loadDashboard(token, profile);
      } catch {
        if (active) logout();
      }
    }

    restoreSession();
    return () => { active = false; };
  }, [token, loadDashboard]);

async function handleLogin(event) {
    event.preventDefault();
    setError('');
    setNotice('');
    setLoading(true);

    try {
      const result = await loginRequest(username.trim(), password);
      const newToken = result.access_token;

      if (!newToken) throw new Error('Backend did not return an access token.');

      sessionStorage.setItem('gcs-token', newToken);
      setToken(newToken);

      const profile = await apiRequest('/api/auth/me', newToken);
      setUser(profile);
      setPassword('');
      setActiveTab(profile.role === 'admin' ? 'audit' : 'dashboard');

      const alreadySeen = localStorage.getItem('gcs-onboarding-seen');
      if (!alreadySeen) {
        setStep(0);
        setShowOnboarding(true);
      }

      await loadDashboard(newToken, profile);
    } catch (err) {
      setError(err.message || t('loginError'));
    } finally {
      setLoading(false);
    }
  }

  async function updateUserRole(target, newRole) {
    if (target.role === newRole) return;

    setError('');
    setNotice('');

    try {
      await apiRequest(`/api/admin/users/${target.id}/role`, token, {
        method: 'PATCH',
        body: { role: newRole }
      });

      setNotice(t('roleUpdated'));
      await loadUsers();
    } catch (err) {
      setError(err.message);
      await loadUsers();
    }
  }

  async function toggleUserStatus(target) {
    const nextStatus = !target.active;

    if (
      !nextStatus &&
      !window.confirm(`${t('confirmDeactivate')} ${target.username}?`)
    ) {
      return;
    }

    setError('');
    setNotice('');

    try {
      await apiRequest(`/api/admin/users/${target.id}/status`, token, {
        method: 'PATCH',
        body: { active: nextStatus }
      });

      setNotice(nextStatus ? t('userActivated') : t('userDeactivated'));
      await loadUsers();
    } catch (err) {
      setError(err.message);
      await loadUsers();
    }
  }

  function finishOnboarding() {
    setShowOnboarding(false);
    localStorage.setItem('gcs-onboarding-seen', 'yes');
  }

  async function speakAlert() {
    if (!token) {
      setError(t('speechUnsupported'));
      return;
    }

    const language = (i18n.resolvedLanguage || i18n.language || 'en')
      .split('-')[0].toLowerCase();

    let audioUrl;

    try {
      setError('');
      const blob = await voiceRequest(
        ['en', 'te', 'hi'].includes(language) ? language : 'en',
        token
      );

      audioUrl = URL.createObjectURL(blob);
      const audio = new Audio(audioUrl);
      audio.onended = () => URL.revokeObjectURL(audioUrl);
      audio.onerror = () => URL.revokeObjectURL(audioUrl);
      await audio.play();
    } catch (err) {
      if (audioUrl) URL.revokeObjectURL(audioUrl);
      setError(err.message || t('speechUnsupported'));
    }
  }

  function testAlert() {
    setAlertVisible(true);
    window.setTimeout(() => setAlertVisible(false), 7000);
  }

  const roleLabel = user
    ? t(user.role === 'admin' ? 'admin' : user.role)
    : '';

  if (!user) {
    return (
      <main className="login-page">
        <header className="topbar">
          <div className="brand">{t('brand')}</div>
          <LanguageSelector language={i18n.language} onChange={changeLanguage} t={t} />
        </header>

        <section className="login-card">
          <div className="brand-mark">S</div>
          <h1>{t('brand')}</h1>
          <p className="muted">{t('subtitle')}</p>

          <form onSubmit={handleLogin}>
            <label htmlFor="username">{t('username')}</label>
            <input
              id="username"
              autoComplete="username"
              value={username}
              onChange={(e) => setUsername(e.target.value)}
              required
            />

            <label htmlFor="password">{t('password')}</label>
            <input
              id="password"
              type="password"
              autoComplete="current-password"
              value={password}
              onChange={(e) => setPassword(e.target.value)}
              required
            />

            {error && <p className="error" role="alert">{error}</p>}

            <button className="primary-button full-width" disabled={loading}>
              {loading ? t('signingIn') : t('signIn')}
            </button>
          </form>

          <div className={`connection ${backendOnline ? 'online' : 'offline'}`}>
            <span className="status-dot" />
            {t('status')}: {backendOnline ? t('connected') : t('disconnected')}
          </div>
        </section>
      </main>
    );
  }

  return (
    <main className="app-shell">
      <header className="topbar">
        <div>
          <div className="brand">{t('brand')}</div>
          <div className="topbar-subtitle">{t('subtitle')}</div>
        </div>

        <div className="topbar-actions">
          <LanguageSelector language={i18n.language} onChange={changeLanguage} t={t} />
          <button className="secondary-button" onClick={logout}>{t('logout')}</button>
        </div>
      </header>

      <section className="welcome-row">
        <div>
          <p className="eyebrow">{t('dashboard')}</p>
          <h1>{t('welcome')}, {user.username || user.name || 'User'}</h1>
          <span className="role-chip">{t('role')}: {roleLabel}</span>
        </div>

        <div className={`connection ${backendOnline ? 'online' : 'offline'}`}>
          <span className="status-dot" />
          {backendOnline ? t('connected') : t('disconnected')}
        </div>
      </section>

      <nav className="section-nav" aria-label={t('dashboard')}>
        {user.role !== 'admin' && (
          <button
            className={`nav-item ${activeTab === 'dashboard' ? 'active' : ''}`}
            onClick={() => setActiveTab('dashboard')}
          >
            {t('dashboard')}
          </button>
        )}

        {user.role === 'commander' && (
          <button
            className={`nav-item ${activeTab === 'missions' ? 'active' : ''}`}
            onClick={() => setActiveTab('missions')}
          >
            {t('missions')}
          </button>
        )}

        {user.role === 'admin' && (
          <>
            <button
              className={`nav-item ${activeTab === 'audit' ? 'active' : ''}`}
              onClick={() => setActiveTab('audit')}
            >
              {t('audit')}
            </button>
            <button
              className={`nav-item ${activeTab === 'users' ? 'active' : ''}`}
              onClick={() => {
                  setActiveTab('users');
                  loadUsers();
                }}
            >
              {t('userManagement')}
            </button>
          </>
        )}
      </nav>

      {activeTab === 'users' && user.role === 'admin' ? (
        <section className="content-panel">
          <div className="panel-heading">
            <div>
              <h2>{t('userManagement')}</h2>
              <p className="muted">{t('userManagementDescription')}</p>
            </div>
            <button className="secondary-button" onClick={loadUsers} disabled={usersLoading}>
              {usersLoading ? t('loading') : t('refresh')}
            </button>
          </div>

          {error && <p className="error" role="alert">{error}</p>}
          {notice && <p className="success-message" role="status">{notice}</p>}

          {usersLoading ? (
            <p role="status">{t('loading')}</p>
          ) : (
            <div className="table-wrapper">
              <table className="users-table">
                <thead>
                  <tr>
                    <th>{t('userId')}</th>
                    <th>{t('username')}</th>
                    <th>{t('role')}</th>
                    <th>{t('accountStatus')}</th>
                    <th>{t('actions')}</th>
                  </tr>
                </thead>
                <tbody>
                  {users.map((item) => (
                    <tr key={item.id}>
                      <td>{item.id}</td>
                      <td>{item.username}</td>
                      <td>
                        <select
                          aria-label={`${t('role')} ${item.username}`}
                          value={item.role}
                          disabled={item.id === user.id}
                          onChange={(e) => updateUserRole(item, e.target.value)}
                        >
                          <option value="operator">{t('operator')}</option>
                          <option value="commander">{t('commander')}</option>
                          <option value="admin">{t('admin')}</option>
                        </select>
                      </td>
                      <td>
                        <span className={`status-label ${item.active ? 'status-active' : 'status-inactive'}`}>
                          {item.active ? t('active') : t('inactive')}
                        </span>
                      </td>
                      <td>
                        <button
                          className="secondary-button small-button"
                          disabled={item.id === user.id}
                          onClick={() => toggleUserStatus(item)}
                        >
                          {item.active ? t('deactivate') : t('activate')}
                        </button>
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>

              {users.length === 0 && <p className="muted">{t('noUsers')}</p>}
            </div>
          )}
        </section>
      ) : (
        <section className="content-panel">
          <div className="panel-heading">
            <div>
              <h2>
                {user.role === 'admin' ? t('audit')
                  : user.role === 'commander' && activeTab === 'missions'
                    ? t('missions')
                    : t('dashboard')}
              </h2>
              <p className="muted">
                {activeTab === 'audit' ? t('auditDescription') : t('rawResponse')}
              </p>
            </div>
            <button
              className="secondary-button"
              onClick={() => loadDashboard(token, user)}
            >
              {t('refresh')}
            </button>
          </div>

          {loading && <p role="status">{t('loading')}</p>}
          {error && <p className="error" role="alert">{error}</p>}

          {!loading && data !== null && (
            activeTab === 'audit' && user.role === 'admin' ? (
              Array.isArray(data) && data.length > 0 ? (
                <div className="audit-table-wrapper">
                  <table className="audit-table">
                    <thead>
                      <tr>
                        <th>{t('auditId')}</th>
                        <th>{t('auditUser')}</th>
                        <th>{t('role')}</th>
                        <th>{t('auditAction')}</th>
                        <th>{t('auditTarget')}</th>
                        <th>{t('auditOutcome')}</th>
                        <th>{t('auditDetails')}</th>
                        <th>{t('auditTime')}</th>
                      </tr>
                    </thead>
                    <tbody>
                      {data.map((log) => (
                        <tr key={log.id}>
                          <td data-label={t('auditId')}>{log.id}</td>
                          <td data-label={t('auditUser')}>{log.username || '—'}</td>
                          <td data-label={t('role')}>
                            {log.role ? t(log.role) : '—'}
                          </td>
                          <td data-label={t('auditAction')}>
                            <span className="audit-action">
                              {log.action || '—'}
                            </span>
                          </td>
                          <td data-label={t('auditTarget')}>{log.target || '—'}</td>
                          <td data-label={t('auditOutcome')}>
                            <span
                              className={`audit-outcome ${
                                log.outcome?.toLowerCase() === 'success'
                                  ? 'audit-success'
                                  : 'audit-failure'
                              }`}
                            >
                              {log.outcome || '—'}
                            </span>
                          </td>
                          <td className="audit-details" data-label={t('auditDetails')}>
                            {log.details || '—'}
                          </td>
                          <td data-label={t('auditTime')}>
                            {log.timestamp
                              ? new Date(log.timestamp).toLocaleString()
                              : '—'}
                          </td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              ) : (
                <p className="muted">{t('noAuditLogs')}</p>
              )
            ) : (
              <pre className="data-view">{JSON.stringify(data, null, 2)}</pre>
            )
          )}

          {!loading && data === null && !error && (
            <p className="muted">{t('noData')}</p>
          )}
        </section>
      )}

      <section className="alert-panel">
        <div>
          <h2>{t('alertTitle')}</h2>
          <p>{t('alertText')}</p>
        </div>
        <div className="alert-actions">
          <button className="secondary-button" onClick={testAlert}>{t('testAlert')}</button>
          <button className="secondary-button" onClick={speakAlert}>{t('voiceAlert')}</button>
        </div>
      </section>

      {alertVisible && (
        <div className="demo-alert" role="alert" aria-live="assertive">
          <strong>{t('alertTitle')}</strong>
          <p>{t('alertText')}</p>
        </div>
      )}

      <footer className="footer">
        <span>{t('noFlightCommands')}</span>
        <button
          className="text-button"
          onClick={() => { setStep(0); setShowOnboarding(true); }}
        >
          {t('replay')}
        </button>
      </footer>

      {showOnboarding && (
        <div className="modal-backdrop">
          <section
            className="onboarding-modal"
            role="dialog"
            aria-modal="true"
            aria-labelledby="onboarding-title"
          >
            <p className="eyebrow">{t('onboarding')}</p>
            <h2 id="onboarding-title">
              {t('stepLabel')} {step + 1} / {onboardingSteps.length}
            </h2>
            <div className="progress-track">
              <div
                className="progress-value"
                style={{ width: `${((step + 1) / onboardingSteps.length) * 100}%` }}
              />
            </div>
            <p className="onboarding-text">{t(onboardingSteps[step])}</p>
            <div className="modal-actions">
              <button
                className="secondary-button"
                disabled={step === 0}
                onClick={() => setStep((value) => value - 1)}
              >
                {t('previous')}
              </button>
              {step < onboardingSteps.length - 1 ? (
                <button
                  className="primary-button"
                  onClick={() => setStep((value) => value + 1)}
                >
                  {t('next')}
                </button>
              ) : (
                <button className="primary-button" onClick={finishOnboarding}>
                  {t('finish')}
                </button>
              )}
            </div>
          </section>
        </div>
      )}
    </main>
  );
}

function LanguageSelector({ language, onChange, t }) {
  return (
    <label className="language-control">
      <span>{t('language')}</span>
      <select
        value={language}
        onChange={(e) => onChange(e.target.value)}
        aria-label={t('language')}
      >
        <option value="en">English</option>
        <option value="te">తెలుగు</option>
        <option value="hi">हिन्दी</option>
      </select>
    </label>
  );
}

export default App;
